#include "ament_index_cpp/get_package_share_directory.hpp"
#include "desktop_teleop_nodes/csv_logger.hpp"
#include "std_msgs/msg/float32.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <motion_estimation/base_led_motion_estimator.hpp>
#include <motion_estimation/faessler_led_motion_estimator.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stdexcept>

// keyboard input detection
#include <atomic>
#include <chrono>
#include <fcntl.h>      // For fcntl()
#include <sys/select.h> // For select()
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace
{
static const std::string NODE_NAME = "teleop_tracking_node";
static const std::string IMAGE_TOPIC = "camera/image_raw";

// GStreamer pipeline for receiving H.264 video via TCP
static const std::string GSTREAMER_PIPELINE = "tcpclientsrc host=192.168.178.50 port=5000 ! "
                                              "h264parse ! "
                                              "avdec_h264 ! "
                                              "videoconvert ! "
                                              "appsink drop=true max-buffers=1 sync=false";
// data logging constants
static const std::string CSV_FILE_NAME = "teleop_tracking_node";
static const std::vector<std::string> DATA_LOGGING_HEADERS = {"timestamp", "X",      "Y",      "Z",
                                                              "deltaX",    "deltaY", "deltaZ", "reprojection_error"};
}; // namespace

namespace teleop_tracking
{
class TeleopTrackingNode : public rclcpp::Node
{
  private:
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twistPublisher_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr reprojectionErrorPublisher_;
    std::unique_ptr<ILedMotionEstimator> ledMotionEstimator_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture video_;
    bool firstVidFrameReceived_ = false;

    // keyboard input detection
    std::atomic<bool> moveTriggerPressed_{false};
    std::thread triggerListenerThread_;
    const char TRIGGER_CHAR = ' ';
    const double MOVEMENT_SCALE_FACTOR = 0.1;

    // data logging
    const rclcpp::Time NODE_START_TIME;

  private:
    void keyListener()
    {
        struct termios oldt, newt;
        tcgetattr(STDIN_FILENO, &oldt);
        newt = oldt;
        newt.c_lflag &= ~(ICANON | ECHO); // Non-canonical mode, no echo
        tcsetattr(STDIN_FILENO, TCSANOW, &newt);

        // Set stdin to non-blocking
        int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);

        while (rclcpp::ok())
        {
            fd_set set;
            struct timeval timeout;
            FD_ZERO(&set);
            FD_SET(STDIN_FILENO, &set);

            timeout.tv_sec = 0;
            timeout.tv_usec = 0;

            int rv = select(STDIN_FILENO + 1, &set, NULL, NULL, &timeout);
            if (rv > 0)
            {
                char c;
                if (read(STDIN_FILENO, &c, 1) > 0)
                {
                    if (c == TRIGGER_CHAR)
                    {
                        moveTriggerPressed_ = true;
                    }
                }
            }
            else
            {
                // Nothing pressed – if previously pressed, reset flag
                moveTriggerPressed_ = false;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(10)); // Prevent CPU hogging
        }

        // Restore terminal
        tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    }

  public:
    TeleopTrackingNode() : Node(NODE_NAME), NODE_START_TIME(this->now())
    {
        // params
        this->declare_parameter<std::string>("led_tracker", "base"); // default is "base"
        std::string ledTrackerAlgo = this->get_parameter("led_tracker").as_string();

        LedMotionEstimatorConfig config;
        config.hsvUpperBound = cv::Scalar(180.0, 48.0, 255.0);
        config.hsvLowerBound = cv::Scalar(0, 0, 200);
        config.ledCoords = {
            {0.0f, 0.0f, 0.0f},      // top LED
            {-35.0f, 6.0f, -5.0f},   // middle row
            {17.0f, 19.0f, -12.0f},  // middle row
            {-28.0f, 30.0f, -17.0f}, // bottom row
            {40.0f, 40.0f, -22.0f},  // bottom row
        }; // coordinates in mm

        std::string packagePath = ament_index_cpp::get_package_share_directory("rpi_teleop_nodes");
        std::string calibFilePath = packagePath + "/camera_calibration.yaml";
        config.calibrationParametersPath = calibFilePath;

        // initialize selected LED tracker
        if (ledTrackerAlgo == "base")
        {
            ledMotionEstimator_ = std::make_unique<BaseLedMotionEstimator>(config, this->get_logger());
        }
        else if (ledTrackerAlgo == "faessler")
        {
            ledMotionEstimator_ = std::make_unique<FaesslerLedMotionEstimator>(config, this->get_logger());
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Unrecognized LED tracking algorithm: %s", ledTrackerAlgo.c_str());
            rclcpp::shutdown();
        }
        RCLCPP_INFO(this->get_logger(), "Using LED tracking algorithm: %s", ledTrackerAlgo.c_str());

        // data logging setup
        CsvDataLogger::getInstance().open(CSV_FILE_NAME, DATA_LOGGING_HEADERS);
        RCLCPP_INFO(this->get_logger(), "Logging initialized to file prefix %s", CSV_FILE_NAME.c_str());

        // define publishers
        twistPublisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/servo_node/delta_twist_cmds", 10);
        reprojectionErrorPublisher_ = this->create_publisher<std_msgs::msg::Float32>("/reprojection_error", 10);

        triggerListenerThread_ = std::thread(&TeleopTrackingNode::keyListener, this);
        RCLCPP_INFO(this->get_logger(), "TeleopTrackingNode successfully initialized.");
        video_.open(GSTREAMER_PIPELINE, cv::CAP_GSTREAMER);
        if (!video_.isOpened())
        {
            throw std::runtime_error(
                "Failed to open video stream. Please ensure a TCP server is already transmitting video.");
        }

        // Timer for updating video stream at ~15 Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(66), // ~15 FPS
                                         std::bind(&TeleopTrackingNode::onVideoUpdate, this));

        RCLCPP_INFO(this->get_logger(), "Waiting for first video frame...");
    }

    ~TeleopTrackingNode()
    {
        CsvDataLogger::getInstance().close();
        if (triggerListenerThread_.joinable())
        {
            triggerListenerThread_.join();
        }
    }

  private:
    void onVideoUpdate()
    {
        cv::Mat frame;
        if (!video_.read(frame))
        {
            RCLCPP_WARN(this->get_logger(), "Failed to read frame. Skipping frame...");
            return;
        }
        else if (!firstVidFrameReceived_)
        {
            RCLCPP_INFO(this->get_logger(), "First successfully read video frame!");
            firstVidFrameReceived_ = true;
        }

        try
        {
            TrackingResult trackingResult = ledMotionEstimator_->update(frame, true);
            if (trackingResult.success)
            {
                // process translation deltas
                // const cv::Mat &translationDelta = ledMotionEstimator_->getTranslationDelta();
                // auto twistMsg = geometry_msgs::msg::TwistStamped();
                // twistMsg.header.stamp = this->get_clock()->now();
                // twistMsg.header.frame_id = "iiwa_base";
                //
                // double deltaX = translationDelta.at<double>(0) * MOVEMENT_SCALE_FACTOR;
                // double deltaY = translationDelta.at<double>(1) * MOVEMENT_SCALE_FACTOR;
                // double deltaZ = translationDelta.at<double>(2) * MOVEMENT_SCALE_FACTOR;
                //
                // double moveX = deltaX * MOVEMENT_SCALE_FACTOR;
                // double moveY = deltaY * MOVEMENT_SCALE_FACTOR;
                // double moveZ = deltaZ * MOVEMENT_SCALE_FACTOR;
                //
                // twistMsg.twist.linear.x = moveZ;
                // twistMsg.twist.linear.y = 0;
                // twistMsg.twist.linear.z = 0;
                //
                // // process absolute translation predictions
                // const cv::Mat &estTranslation = ledMotionEstimator_->getTranslation();
                // double estX = estTranslation.at<double>(0);
                // double estY = estTranslation.at<double>(1);
                // double estZ = estTranslation.at<double>(2);
                //
                // // data logging
                // rclcpp::Duration timestamp = this->now() - NODE_START_TIME;
                // CsvDataLogger::getInstance().addDataPoint(
                //     {timestamp.seconds(), estX, estY, estZ, deltaX, deltaY, deltaZ, trackingResult.reprojectionErr});
                //
                // // send move message
                // if (moveTriggerPressed_)
                // {
                //     RCLCPP_INFO(get_logger(), "Sending twist: x = %.2f, y = %.2f, z = %.2f", moveX, moveY, moveZ);
                //     twistPublisher_->publish(twistMsg);
                // }
            }
            else if (!trackingResult.success)
            {
                // RCLCPP_WARN(this->get_logger(), "solvePnP for frame unsuccessful skipping");
            }
        }
        catch (cv_bridge::Exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        }
    }
};
} // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<teleop_tracking::TeleopTrackingNode>());
    rclcpp::shutdown();
    return 0;
}
