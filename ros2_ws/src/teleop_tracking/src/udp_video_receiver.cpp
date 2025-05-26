#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

class UDPVideoReceiver : public rclcpp::Node
{
  private:
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture video_;

  public:
    UDPVideoReceiver() : Node("udp_video_receiver")
    {
        publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);

        // GStreamer pipeline for receiving H.264 video over UDP
        std::string pipeline = "udpsrc port=5000 ! application/x-rtp, encoding-name=H264 ! "
                               "rtph264depay ! avdec_h264 ! videoconvert ! appsink";

        video_.open(pipeline, cv::CAP_GSTREAMER);

        if (!video_.isOpened())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open video stream");
            return;
        }

        // Timer for publishing at ~15 Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(66), // ~15 FPS
                                         std::bind(&UDPVideoReceiver::publish_frame, this));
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
    auto node = std::make_shared<UDPVideoReceiver>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
