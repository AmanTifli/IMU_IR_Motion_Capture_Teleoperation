#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <string.h>
#include <unistd.h>

class MouseButtonNode : public rclcpp::Node
{
  public:
    MouseButtonNode(const std::string &device_path) : Node("mouse_button_node"), mouseFd_(-1), buttonPressed_(false)
    {
        // Open input device
        mouseFd_ = open(device_path.c_str(), O_RDONLY | O_NONBLOCK);
        if (mouseFd_ < 0)
        {
            RCLCPP_FATAL(this->get_logger(), "Failed to open %s: %s", device_path.c_str(), strerror(errno));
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
        struct input_event ev;
        while (true)
        {
            ssize_t n = read(mouseFd_, &ev, sizeof(ev));
            if (n == -1)
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                    break; // no more events
                else
                {
                    RCLCPP_ERROR(this->get_logger(), "Read error: %s", strerror(errno));
                    break;
                }
            }
            if (n == sizeof(ev))
            {
                if (ev.type == EV_KEY && ev.code == BTN_LEFT)
                {
                    buttonPressed_ = (ev.value != 0);
                }
            }
        }

        std_msgs::msg::Bool msg;
        msg.data = buttonPressed_;
        publisher_->publish(msg);
    }

    int mouseFd_;
    bool buttonPressed_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    if (argc < 2)
    {
        RCLCPP_ERROR(rclcpp::get_logger("mouse_button_node"),
                     "Usage: ros2 run <package> mouse_button_node /dev/input/eventX");
        return 1;
    }

    auto node = std::make_shared<MouseButtonNode>(argv[1]);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
