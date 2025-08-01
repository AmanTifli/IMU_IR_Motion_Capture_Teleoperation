#include "std_msgs/msg/float32.hpp"
#include <cstdio>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <motion_estimation/base_led_motion_estimator.hpp>
#include <motion_estimation/faessler_led_motion_estimator.hpp>
#include <motion_estimation/led_motion_estimator_interface.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
static const std::string NODE_NAME = "rpi_teleop_tracking_node";
static const std::string VIDEO_DEVICE = "/dev/video0";
}; // namespace

namespace teleop_tracking
{
class RpiLedTrackingNode : public rclcpp::Node
{
  private:
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twistPublisher_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr reprojectionErrorPublisher_;
    std::unique_ptr<ILedMotionEstimator> ledMotionEstimator_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture video_;

  public:
    RpiLedTrackingNode() : Node(NODE_NAME)
    {
        // params
        this->declare_parameter<std::string>("led_tracker", "base"); // default is "base"
        std::string ledTrackerAlgo = this->get_parameter("led_tracker").as_string();

        // initialize selected LED tracker
        if (ledTrackerAlgo == "base")
        {
            ledMotionEstimator_ = std::make_unique<BaseLedMotionEstimator>(
                cv::Scalar(0, 0, 200), cv::Scalar(180, 40, 255), this->get_logger());
        }
        else if (ledTrackerAlgo == "faessler")
        {
            ledMotionEstimator_ = std::make_unique<FaesslerLedMotionEstimator>(
                cv::Scalar(0, 0, 200), cv::Scalar(180, 40, 255), this->get_logger());
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Unrecognized LED tracking algorithm: %s", ledTrackerAlgo.c_str());
            rclcpp::shutdown();
        }
        RCLCPP_INFO(this->get_logger(), "Using LED tracking algorithm: %s", ledTrackerAlgo.c_str());

        // define publishers
        twistPublisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/servo_node/delta_twist_cmds", 10);
        reprojectionErrorPublisher_ = this->create_publisher<std_msgs::msg::Float32>("/reprojection_error", 10);

        RCLCPP_INFO(this->get_logger(), "TeleopTrackingNode successfully initialized.");

        video_.open(VIDEO_DEVICE, cv::CAP_V4L2);
        video_.set(cv::CAP_PROP_FRAME_WIDTH, 640);
        video_.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
        video_.set(cv::CAP_PROP_FPS, 30);
        if (!video_.isOpened())
        {
            throw std::runtime_error(
                "Failed to open video stream. Please ensure a TCP server is already transmitting video.");
        }

        // Timer for updating video stream at ~15 Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(66), // ~15 FPS
                                         std::bind(&RpiLedTrackingNode::onVideoUpdate, this));

        RCLCPP_INFO(this->get_logger(), "Waiting for first video frame...");
    }

    void onVideoUpdate()
    {
        cv::Mat frame;
        if (!video_.read(frame))
        {
            RCLCPP_WARN(this->get_logger(), "Failed to read frame. Skipping frame...");
            return;
        }

        TrackingResult trackingResult = ledMotionEstimator_->update(frame, true);
        if (trackingResult.success)
        {
        }
        else if (!trackingResult.success)
        {
            // RCLCPP_WARN(this->get_logger(), "solvePnP for frame unsuccessful skipping");
        }
    }
};

}; // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<teleop_tracking::RpiLedTrackingNode>());
    rclcpp::shutdown();
    return 0;
}
