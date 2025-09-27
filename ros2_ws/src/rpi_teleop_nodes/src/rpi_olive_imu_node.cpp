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
    // publishers subscribers
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr headPublisher_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr headImuSubscriber_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr controllerPublisher_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr controllerImuSubscriber_;

    // topic strings
    std::string headImuTopic_;
    std::string headPublishTopic_;
    std::string controllerImuTopic_;
    std::string controllerPublishTopic_;

  public:
    RpiOliveImuNode() : Node(NODE_NAME)
    {
        // parameter handling
        headImuTopic_ = this->declare_parameter<std::string>("head_input_topic", "/olive/imu/id001/ahrs");
        headPublishTopic_ = this->declare_parameter<std::string>("head_output_topic", "/rpi_imu/hat");
        controllerImuTopic_ = this->declare_parameter<std::string>("controller_input_topic", "/olive/imu/id002/ahrs");
        controllerPublishTopic_ =
            this->declare_parameter<std::string>("controller_output_topic", "/rpi_imu/controller");

        // pub sub head imu
        headImuSubscriber_ = this->create_subscription<sensor_msgs::msg::Imu>(
            headImuTopic_, rclcpp::SensorDataQoS(), std::bind(&RpiOliveImuNode::headImuSubCallback, this, _1));
        headPublisher_ = this->create_publisher<sensor_msgs::msg::Imu>(headPublishTopic_, rclcpp::SensorDataQoS());

        // pub sub controller imu
        controllerImuSubscriber_ = this->create_subscription<sensor_msgs::msg::Imu>(
            controllerImuTopic_, rclcpp::SensorDataQoS(),
            std::bind(&RpiOliveImuNode::controllerImuSubCallback, this, _1));
        controllerPublisher_ =
            this->create_publisher<sensor_msgs::msg::Imu>(controllerPublishTopic_, rclcpp::SensorDataQoS());

        RCLCPP_INFO(this->get_logger(), "Node %s initialized", NODE_NAME.c_str());
    }

  private:
    void headImuSubCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        sensor_msgs::msg::Imu msgOut = *msg;

        msgOut.header.stamp = this->now();
        headPublisher_->publish(msgOut);

        RCLCPP_INFO_ONCE(this->get_logger(), "Publishing head imu topic %s...", headPublishTopic_.c_str());
    }

    void controllerImuSubCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        sensor_msgs::msg::Imu msgOut = *msg;

        msgOut.header.stamp = this->now();
        controllerPublisher_->publish(msgOut);

        RCLCPP_INFO_ONCE(this->get_logger(), "Publishing controller imu topic %s...", controllerPublishTopic_.c_str());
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
