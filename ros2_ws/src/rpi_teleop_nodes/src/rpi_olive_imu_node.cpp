#include "sensor_msgs/msg/imu.hpp"
#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

using std::placeholders::_1;

namespace
{
static const std::string NODE_NAME = "rpi_olive_imu_node";
}; // namespace

namespace teleop_tracking
{
class RpiOliveImuNode : public rclcpp::Node
{
  private:
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imuPublisher_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr oliveImuSubscriber_;

    std::string oliveImuTopic_ = "/olive/imu/id001/ahrs";
    std::string publishTopic_ = "/rpi_imu/hat";

  public:
    RpiOliveImuNode() : Node(NODE_NAME)
    {
        // parameter handling
        this->declare_parameter<std::string>("input_topic", "/olive/imu/id001/ahrs");
        this->declare_parameter<std::string>("output_topic", "/rpi_imu/hat");
        oliveImuTopic_ = this->get_parameter("input_topic").as_string();
        publishTopic_ = this->get_parameter("output_topic").as_string();

        // init pub and sub
        oliveImuSubscriber_ = this->create_subscription<sensor_msgs::msg::Imu>(
            oliveImuTopic_, rclcpp::SensorDataQoS(), std::bind(&RpiOliveImuNode::olveImuSubCallback, this, _1));
        imuPublisher_ = this->create_publisher<sensor_msgs::msg::Imu>(publishTopic_, rclcpp::SensorDataQoS());

        RCLCPP_INFO(this->get_logger(), "Node %s initialized", NODE_NAME.c_str());
    }

  private:
    void olveImuSubCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        sensor_msgs::msg::Imu msgOut = *msg;
        imuPublisher_->publish(msgOut);
    }
};
} // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<teleop_tracking::RpiOliveImuNode>());
    rclcpp::shutdown();
    return 0;
}
