#include <chrono>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <memory>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

// constants
namespace
{
static const std::string NODE_NAME = "rpi_camera_node";
const std::string GSTREAMER_PIPELINE_STR =
    "libcamerasrc ! video/x-raw,framerate=15/1,format=RGB,width=640,height=480 ! "
    "videoconvert ! video/x-raw,format=BGR ! appsink";
constexpr int PUBLISHER_PERIOD_MS = 100;

} // namespace

class RpiCameraNode : public rclcpp::Node
{
  private:
    std::shared_ptr<image_transport::ImageTransport> imageTransport_ = nullptr;
    image_transport::Publisher imagePublisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture video_;

  public:
    RpiCameraNode() : Node(NODE_NAME)
    {
        // Declare plugin parameters early
        this->declare_parameter("compressed_image_transport.format", "jpeg");
        this->declare_parameter("compressed_image_transport.jpeg_quality", 30);

        // Minimal GStreamer pipeline using libcamerasrc
        video_.open(GSTREAMER_PIPELINE_STR, cv::CAP_GSTREAMER);

        if (!video_.isOpened())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open camera");
            rclcpp::shutdown();
        }

        timer_ = this->create_wall_timer(std::chrono::milliseconds(PUBLISHER_PERIOD_MS),
                                         std::bind(&RpiCameraNode::timer_callback, this));
        RCLCPP_INFO(this->get_logger(), "RpiCameraNode started.");
    }

  private:
    void init_image_publisher()
    {
        imageTransport_ = std::make_shared<image_transport::ImageTransport>(shared_from_this());
        imagePublisher_ = imageTransport_->advertise("camera/image", 10);
        RCLCPP_INFO(this->get_logger(), "ImageTransport initialized.");
    }

    void timer_callback()
    {
        if (imageTransport_ == nullptr)
        {
            // initialized later due to use of shared_from_this()
            init_image_publisher();
            RCLCPP_INFO(this->get_logger(), "Beginning video transmission...");
        }

        cv::Mat frame;
        if (!video_.read(frame))
        {
            RCLCPP_WARN(this->get_logger(), "Failed to capture image");
            return;
        }

        std_msgs::msg::Header header;
        header.stamp = this->now();
        header.frame_id = "camera_frame";

        auto msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
        imagePublisher_.publish(*msg);
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RpiCameraNode>());
    rclcpp::shutdown();
    return 0;
}
