#include <cstdio>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <memory>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
static const std::string NODE_NAME = "teleop_tracking_node";
static const std::string IMAGE_TOPIC = "camera/image";
}; // namespace

class TeleopTrackingNode : public rclcpp::Node
{
  private:
    std::shared_ptr<image_transport::ImageTransport> imageTransport_;
    image_transport::Subscriber imageSubscriber_;
    bool initialized_ = false;

  public:
    TeleopTrackingNode() : Node(NODE_NAME) { this->declare_parameter("image_transport", "compressed"); }

    void initialize()
    {
        imageTransport_ = std::make_shared<image_transport::ImageTransport>(shared_from_this());

        // Subscribe to the camera image topic
        imageSubscriber_ = imageTransport_->subscribe(
            IMAGE_TOPIC, 10, std::bind(&TeleopTrackingNode::image_callback, this, std::placeholders::_1));
        initialized_ = true;
    }

  private:
    void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
    {
        // guard against uninitialized use
        if (!initialized_)
        {
            RCLCPP_ERROR(this->get_logger(), "image_callback called before initialize!");
            return;
        }

        try
        {
            // Convert ROS image to OpenCV format
            cv::Mat frame = cv_bridge::toCvShare(msg, "bgr8")->image;

            // Display the image
            cv::imshow("Camera Feed", frame);
            cv::waitKey(1); // Required to keep the image window responsive
        }
        catch (cv_bridge::Exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        }
    }
};

int main(int argc, char **argv)
{

    rclcpp::init(argc, argv);

    // create and init our node
    auto teleop_node = std::make_shared<TeleopTrackingNode>();
    teleop_node->initialize();

    rclcpp::spin(teleop_node);
    rclcpp::shutdown();
    return 0;
}
