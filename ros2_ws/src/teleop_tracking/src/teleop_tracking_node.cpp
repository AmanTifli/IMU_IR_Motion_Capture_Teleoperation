#include "teleop_tracking/led_motion_estimator.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <opencv2/core/types.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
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
}; // namespace

namespace teleop_tracking
{
class TeleopTrackingNode : public rclcpp::Node
{
  private:
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twistPublisher_;
    LedMotionEstimator ledMotionEstimator_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture video_;
    bool firstVidFrameReceived_ = false;

    // keyboard input detection
    std::atomic<bool> moveTriggerPressed_{false};
    std::thread triggerListenerThread_;
    const char TRIGGER_CHAR = ' ';
    const double MOVEMENT_SCALE_FACTOR = 0.1;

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
    TeleopTrackingNode() : Node(NODE_NAME), ledMotionEstimator_(cv::Scalar(0, 0, 200), cv::Scalar(180, 40, 255))
    {
        twistPublisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/servo_node/delta_twist_cmds", 10);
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
            bool pnpSucess = ledMotionEstimator_.updateVideoTracking(frame, true);
            if (pnpSucess && moveTriggerPressed_)
            {
                const cv::Mat &translationDelta = ledMotionEstimator_.getTranslationDelta();
                auto twistMsg = geometry_msgs::msg::TwistStamped();
                twistMsg.header.stamp = this->get_clock()->now();
                twistMsg.header.frame_id = "iiwa_base";

                double deltaX = translationDelta.at<double>(0) * MOVEMENT_SCALE_FACTOR;
                double deltaY = translationDelta.at<double>(1) * MOVEMENT_SCALE_FACTOR;
                double deltaZ = 0;

                twistMsg.twist.linear.x = deltaX;
                twistMsg.twist.linear.y = deltaY;
                // twistMsg.twist.linear.z = translationDelta.at<double>(2) * MOVEMENT_SCALE_FACTOR;
                twistMsg.twist.linear.z = deltaZ;

                RCLCPP_INFO(get_logger(), "Translation: x = %.2f, y = %.2f, z = %.2f", deltaX, deltaY, deltaZ);

                twistPublisher_->publish(twistMsg);
            }
            else if (!pnpSucess)
            {
                RCLCPP_WARN(this->get_logger(), "solvePnP for frame unsuccessful skipping");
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
