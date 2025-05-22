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
    cv::Scalar hsvLowerBound_;
    cv::Scalar hsvUpperBound_;

  public:
    RpiCameraNode() : Node(NODE_NAME)
    {
        this->declare_parameter("compressed_image_transport.format", "png");
        this->declare_parameter("compressed_image_transport.png_level", 4);
        this->declare_parameter<std::vector<int>>("hsv_lower_bound", {0, 0, 200});
        this->declare_parameter<std::vector<int>>("hsv_upper_bound", {180, 40, 255});

        auto hsvLowerParam = this->get_parameter("hsv_lower_bound").as_integer_array();
        auto hsvUpperParam = this->get_parameter("hsv_upper_bound").as_integer_array();
        hsvLowerBound_ = cv::Scalar(hsvLowerParam[0], hsvLowerParam[1], hsvLowerParam[2]);
        hsvUpperBound_ = cv::Scalar(hsvUpperParam[0], hsvUpperParam[1], hsvUpperParam[2]);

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
        imagePublisher_ = imageTransport_->advertise("camera/hsv_filter/image", 10);
        RCLCPP_INFO(this->get_logger(), "ImageTransport initialized.");
    }

    cv::Mat getBinaryMask(const cv::Mat &hsvFrame)
    {
        cv::Mat mask;
        cv::inRange(hsvFrame, hsvLowerBound_, hsvUpperBound_, mask);

        // clean the mask
        cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
        cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

        return mask;
    }

    void timer_callback()
    {
        if (imageTransport_ == nullptr)
        {
            // initialized later due to use of shared_from_this()
            init_image_publisher();
            RCLCPP_INFO(this->get_logger(), "Beginning video transmission...");
        }

        cv::Mat rawVideoFrame;
        if (!video_.read(rawVideoFrame))
        {
            RCLCPP_WARN(this->get_logger(), "Failed to capture image");
            return;
        }

        // Convert the frame from BGR to HSV color space
        cv::Mat hsvFrame;
        cv::cvtColor(rawVideoFrame, hsvFrame, cv::COLOR_BGR2HSV);

        // get white on black masked frame
        cv::Mat maskedFrame = getBinaryMask(hsvFrame);

        std_msgs::msg::Header header;
        header.stamp = this->now();
        header.frame_id = "camera_frame";

        auto msg = cv_bridge::CvImage(header, "mono8", maskedFrame).toImageMsg();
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
