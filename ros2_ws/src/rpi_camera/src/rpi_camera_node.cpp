#include <chrono>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.h>
#include <memory>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>

class RpiCameraNode : public rclcpp::Node
{
  private:
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr imagePublisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture video_;

  public:
    RpiCameraNode() : Node("rpi_camera_node")
    {
        imagePublisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);
        timer_ =
            this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&RpiCameraNode::timer_callback, this));
        // Minimal GStreamer pipeline using libcamerasrc
        video_.open("libcamerasrc ! video/x-raw,format=RGB,width=640,height=480 ! videoconvert ! "
                    "video/x-raw,format=BGR ! appsink",
                    cv::CAP_GSTREAMER);

        if (!video_.isOpened())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open camera");
            rclcpp::shutdown();
        }

        RCLCPP_INFO(this->get_logger(), "RpiCameraNode started.");
    }

  private:
    void timer_callback()
    {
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
        imagePublisher_->publish(*msg);
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RpiCameraNode>());
    rclcpp::shutdown();
    return 0;
}
