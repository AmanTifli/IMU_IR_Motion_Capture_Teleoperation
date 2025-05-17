#include <chrono>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <memory>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>

class RpiCameraNode : public rclcpp::Node
{
  private:
    image_transport::Publisher imagePublisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture video_;

  public:
    RpiCameraNode() : Node("rpi_camera_node")
    {
        image_transport::ImageTransport it(shared_from_this());
        imagePublisher_ = it.advertise("camera/image", 10);

        // Minimal GStreamer pipeline using libcamerasrc
        video_.open("libcamerasrc ! video/x-raw,format=RGB,width=640,height=480 ! videoconvert ! "
                    "video/x-raw,format=BGR ! appsink",
                    cv::CAP_GSTREAMER);

        if (!video_.isOpened())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open camera");
            rclcpp::shutdown();
        }

        timer_ =
            this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&RpiCameraNode::timer_callback, this));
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
