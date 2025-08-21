#include "geometry_msgs/msg/quaternion.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

#include <array>
#include <rclcpp/node.hpp>
#include <string>
#include <unordered_map>

using std::placeholders::_1;

namespace
{
static const std::string NODE_NAME = "rpi_imu_node";
}; // namespace

namespace teleop_tracking
{
class RpiOliveImuNode : public rclcpp::Node
{
  private:
    // Variables
    std::string topic_mcu1_;
    std::unordered_map<int, std::string> mcu_frame_ids_;

    // Subscribers
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_mcu1_;

    // Publishers
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_mcu1_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_controller_data_;

  public:
    RpiOliveImuNode() : Node(NODE_NAME)
    {
        // Topics for the four MCUs
        topic_mcu1_ = "/torso_esp";

        // Frame IDs
        mcu_frame_ids_[1] = "rpi_hat_link";

        // Subscribers
        sub_mcu1_ = create_subscription<std_msgs::msg::Int32MultiArray>(
            topic_mcu1_, 10, std::bind(&RpiOliveImuNode::callback_mcu1, this, _1));

        // Publishers
        pub_imu_mcu1_ = create_publisher<sensor_msgs::msg::Imu>("/rpi_imu/hat_imu", 10);
        pub_controller_data_ = create_publisher<std_msgs::msg::Float32MultiArray>("/controller_data", 10);
    }

  private:
    void callback_mcu1(const std_msgs::msg::Int32MultiArray::SharedPtr msg) { process_array(msg, 1); }

    void process_array(const std_msgs::msg::Int32MultiArray::SharedPtr msg, int mcu_number)
    {
        // immediately get timestamp on receipt
        auto timestamp = this->now();

        const auto &data = msg->data;
        if (data.size() < 9)
        {
            RCLCPP_WARN(this->get_logger(), "MCU %d data too short", mcu_number);
            return;
        }

        // Quaternion
        float qx = data[5] / 10000.0f;
        float qy = data[6] / 10000.0f;
        float qz = data[7] / 10000.0f;
        float qw = data[8] / 10000.0f;

        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = timestamp;
        imu_msg.header.frame_id = mcu_frame_ids_[mcu_number];

        imu_msg.orientation.x = qx;
        imu_msg.orientation.y = qy;
        imu_msg.orientation.z = qz;
        imu_msg.orientation.w = qw;

        imu_msg.orientation_covariance.fill(0.0);
        imu_msg.angular_velocity_covariance.fill(0.0);
        imu_msg.linear_acceleration_covariance.fill(0.0);

        switch (mcu_number)
        {
        case 1:
            pub_imu_mcu1_->publish(imu_msg);
            RCLCPP_DEBUG(this->get_logger(), "Publishing rpi_hat_imu");
            break;
        default:
            RCLCPP_WARN(this->get_logger(), "Unknown MCU number: %d", mcu_number);
            break;
        }
    };
};
} // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<teleop_tracking::RpiOliveImuNode>());
    rclcpp::shutdown();
    return 0;
}
