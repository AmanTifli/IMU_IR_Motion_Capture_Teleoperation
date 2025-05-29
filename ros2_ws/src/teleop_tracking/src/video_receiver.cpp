#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

class VideoReceiver : public rclcpp::Node
{
  private:
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture video_;

  public:
    VideoReceiver() : Node("udp_video_receiver")
    {
        publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);

        // GStreamer pipeline for receiving H.264 video
        std::string pipeline = "tcpclientsrc host=192.168.178.50 port=5000 ! "
                               "h264parse ! "
                               "avdec_h264 ! "
                               "videoconvert ! "
                               "appsink drop=true max-buffers=1 sync=false";

        video_.open(pipeline, cv::CAP_GSTREAMER);

        if (!video_.isOpened())
        {
            RCLCPP_ERROR(this->get_logger(),
                         "Failed to open video stream. Please ensure a TCP server is already transmitting video.");
            return;
        }

        // Timer for publishing at ~15 Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(66), // ~15 FPS
                                         std::bind(&VideoReceiver::publish_frame, this));
        RCLCPP_INFO(this->get_logger(), "Image publisher initialized");
    }

  private:
    void publish_frame()
    {
        cv::Mat frame;
        if (!video_.read(frame))
        {
            RCLCPP_WARN(this->get_logger(), "Failed to read frame");
            return;
        }

        auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg();
        msg->header.stamp = this->now();
        publisher_->publish(*msg);
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VideoReceiver>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
