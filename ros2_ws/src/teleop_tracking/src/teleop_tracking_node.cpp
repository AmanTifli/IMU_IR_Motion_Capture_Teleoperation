#include "teleop_tracking/motion_estimator.hpp"
#include <cstdio>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <memory>
#include <opencv2/opencv.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
static const std::string NODE_NAME = "teleop_tracking_node";
static const std::string IMAGE_TOPIC = "camera/hsv_filter/image";
}; // namespace

namespace teleop_tracking
{
class TeleopTrackingNode : public rclcpp::Node
{
  private:
    MotionEstimator motionEstimator_;
    std::shared_ptr<image_transport::ImageTransport> imageTransport_;
    image_transport::Subscriber imageSubscriber_;
    bool firstImageReceived_ = false;
    bool initialized_ = false;

  public:
    TeleopTrackingNode() : Node(NODE_NAME), motionEstimator_(cv::Scalar(0, 0, 200), cv::Scalar(180, 40, 255))
    {
        this->declare_parameter("image_transport", "compressed");
    }

    void initialize()
    {
        imageTransport_ = std::make_shared<image_transport::ImageTransport>(shared_from_this());

        // Subscribe to the camera image topic
        imageSubscriber_ = imageTransport_->subscribe(
            IMAGE_TOPIC, 10, std::bind(&TeleopTrackingNode::imageCallback, this, std::placeholders::_1));
        initialized_ = true;

        RCLCPP_INFO(this->get_logger(), "TeleopTrackingNode successfully initialized.");
        RCLCPP_INFO(this->get_logger(), "Waiting for first video frame...");
    }

  private:
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
    {
        // guard against uninitialized use
        if (!initialized_)
        {
            RCLCPP_ERROR(this->get_logger(), "imageCallback called before initialize!");
            return;
        }

        if (!firstImageReceived_)
        {
            RCLCPP_INFO(this->get_logger(), "Received video frame!");
            firstImageReceived_ = true;
        }

        try
        {
            // Convert ROS image to OpenCV format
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

    // create and init our node
    auto teleop_node = std::make_shared<teleop_tracking::TeleopTrackingNode>();
    teleop_node->initialize();

    rclcpp::spin(teleop_node);
    rclcpp::shutdown();
    return 0;
}
