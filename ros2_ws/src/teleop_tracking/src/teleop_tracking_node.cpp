#include "teleop_tracking/motion_estimator.hpp"
#include <cstdio>
#include <cv_bridge/cv_bridge.hpp>
#include <memory>
#include <opencv2/opencv.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace
{
static const std::string NODE_NAME = "teleop_tracking_node";
static const std::string IMAGE_TOPIC = "camera/image_raw";
}; // namespace

namespace teleop_tracking
{
class TeleopTrackingNode : public rclcpp::Node
{
  private:
    MotionEstimator motionEstimator_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr imageSubscriber_;
    bool firstImageReceived_ = false;
    bool initialized_ = false;

  public:
    TeleopTrackingNode() : Node(NODE_NAME), motionEstimator_(cv::Scalar(0, 0, 200), cv::Scalar(180, 40, 255))
    {
        imageSubscriber_ = this->create_subscription<sensor_msgs::msg::Image>(
            IMAGE_TOPIC, 10, std::bind(&TeleopTrackingNode::imageCallback, this, std::placeholders::_1));
        initialized_ = true;

        RCLCPP_INFO(this->get_logger(), "TeleopTrackingNode successfully initialized.");
        RCLCPP_INFO(this->get_logger(), "Waiting for first video frame...");
    }

  private:
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
    {
        if (!firstImageReceived_)
        {
            RCLCPP_INFO(this->get_logger(), "Received video frame!");
            firstImageReceived_ = true;
        }

        try
        {
            cv::Mat frame = cv_bridge::toCvShare(msg, "bgr8")->image;
            motionEstimator_.updateVideoTracking(frame, true);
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
    auto teleop_node = std::make_shared<teleop_tracking::TeleopTrackingNode>();
    rclcpp::spin(teleop_node);
    rclcpp::shutdown();
    return 0;
}
