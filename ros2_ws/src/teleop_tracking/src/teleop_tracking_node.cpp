#include "teleop_tracking/led_motion_estimator.hpp"
#include <cstdio>
#include <cv_bridge/cv_bridge.hpp>
#include <memory>
#include <opencv2/core/types.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stdexcept>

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
    LedMotionEstimator ledMotionEstimator_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture video_;
    bool firstVidFrameReceived_ = false;

  public:
    TeleopTrackingNode() : Node(NODE_NAME), ledMotionEstimator_(cv::Scalar(0, 0, 200), cv::Scalar(180, 40, 255))
    {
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
            if (pnpSucess)
            {
                const cv::Mat &tvec = ledMotionEstimator_.getTranslation();
                const cv::Mat &rvec = ledMotionEstimator_.getRotation();

                RCLCPP_INFO(this->get_logger(), "========================================");
                RCLCPP_INFO(get_logger(),
                            "Translation: x = %.2f, y = %.2f, z = %.2f | Rotation: x = %.2f, y = "
                            "%.2f, z = %.2f",
                            tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2), rvec.at<double>(0),
                            rvec.at<double>(1), rvec.at<double>(2));
            }
            else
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
