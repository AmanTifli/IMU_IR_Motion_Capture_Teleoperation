#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <string.h>
#include <string>
#include <unistd.h>

class MouseButtonNode : public rclcpp::Node
{
  public:
    MouseButtonNode() : Node("mouse_button_node"), mouseFd_(-1), buttonPressed_(false)
    {
        // std::string devicePath = this->declare_parameter<std::string>(
        //     "device_path", "/dev/input/by-id/usb-Logitech_Wireless_Receiver-event-mouse");

        this->declare_parameter<std::string>("device_path");

        std::string devicePath;
        if (!this->get_parameter("device_path", devicePath) || devicePath.empty())
        {
            RCLCPP_FATAL(this->get_logger(), "Mandatory paramter 'device_path' not provided. Exiting.");
            rclcpp::shutdown();
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Using device %s", devicePath.c_str());
        // Open input device
        mouseFd_ = open(devicePath.c_str(), O_RDONLY | O_NONBLOCK);
        if (mouseFd_ < 0)
        {
            RCLCPP_FATAL(this->get_logger(), "Failed to open %s: %s. Exiting.", devicePath.c_str(), strerror(errno));
            rclcpp::shutdown();
            return;
        }

        publisher_ = this->create_publisher<std_msgs::msg::Bool>("teleop_button", 10);

        // Timer at 60Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(1000 / 60),
                                         std::bind(&MouseButtonNode::timerCallback, this));
    }

    ~MouseButtonNode()
    {
        if (mouseFd_ >= 0)
        {
            close(mouseFd_);
        }
    }

  private:
    void timerCallback()
    {
        // Poll events
        while (true)
        {
            buttonPressed_ = isButtonPressed();

            // only print info if state changed
            if (buttonPressed_ != lastState_)
            {
                RCLCPP_INFO(this->get_logger(), "Button state changed: %b", buttonPressed_);
            }
        }

        std_msgs::msg::Bool msg;
        msg.data = buttonPressed_;
        publisher_->publish(msg);

        lastState_ = buttonPressed_;
    }

    bool isButtonPressed()
    {
        bool pressed = false;
        struct input_event ev;
        ssize_t n = read(mouseFd_, &ev, sizeof(ev));
        if (n == -1)
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK)
                return pressed; // no more events
            else
            {
                RCLCPP_ERROR(this->get_logger(), "Read error: %s", strerror(errno));
                return pressed;
            }
        }
        if (n == sizeof(ev))
        {
            if (ev.type == EV_KEY && ev.code == BTN_LEFT)
            {
                pressed = (ev.value != 0);
            }
        }

        return pressed;
    }

    int mouseFd_;
    bool buttonPressed_;
    bool lastState_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MouseButtonNode>());
    rclcpp::shutdown();
    return 0;
}
