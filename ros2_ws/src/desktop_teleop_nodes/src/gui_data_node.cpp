#include "moveit_msgs/msg/servo_status.hpp"
#include <moveit_msgs/msg/servo_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int8.hpp>

namespace // file constants
{
const std::string NODE_NAME = "gui_data_node";
}

namespace teleop_tracking
{
using moveit_msgs::msg::ServoStatus;

class GuiDataNode : public rclcpp::Node
{
  private:
    rclcpp::Subscription<ServoStatus>::SharedPtr servoStatusSubscriber_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr systemStatusPublisher_;
    int prevState_ = ServoStatus::NO_WARNING;
    rclcpp::Time lastStateTime_;

  public:
    GuiDataNode() : Node(NODE_NAME)
    {
        servoStatusSubscriber_ = this->create_subscription<ServoStatus>(
            "/servo_server/status", 10, std::bind(&GuiDataNode::statusCallback, this, std::placeholders::_1));

        systemStatusPublisher_ = this->create_publisher<std_msgs::msg::Int8>("/teleop/status_filtered", 10);

        lastStateTime_ = this->now();

        RCLCPP_INFO(this->get_logger(), "GuiDataNode initialized");
    }

  private:
    void statusCallback(const ServoStatus::SharedPtr msg)
    {
        RCLCPP_INFO_ONCE(this->get_logger(), "Publishing filtered status...");

        rclcpp::Time now = this->now();
        int incoming = msg->code;

        int displayState = incoming;

        // Hysteresis: if we just saw a warning/critical, keep it alive for 0.5 s
        if (incoming == ServoStatus::NO_WARNING && (now - lastStateTime_).seconds() < 0.5 &&
            prevState_ > ServoStatus::NO_WARNING)
        {
            displayState = prevState_;
        }
        else
        {
            lastStateTime_ = now;
        }

        std_msgs::msg::Int8 out;
        out.data = displayState;
        systemStatusPublisher_->publish(out);

        prevState_ = displayState;
    }
};
} // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<teleop_tracking::GuiDataNode>());
    rclcpp::shutdown();
    return 0;
}
