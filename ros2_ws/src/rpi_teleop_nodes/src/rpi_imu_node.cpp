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
class RpiImuNode : public rclcpp::Node
{
  private:
    // Variables
    std::string topic_mcu1_, topic_mcu2_, topic_mcu3_, topic_mcu4_;
    int mcu_with_pins_;
    std::unordered_map<int, std::string> mcu_frame_ids_;

    // Subscribers
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_mcu1_;
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_mcu2_;
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_mcu3_;
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_mcu4_;

    // Publishers
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_mcu1_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_mcu2_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_mcu3_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_mcu4_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_controller_data_;

  public:
    RpiImuNode() : Node(NODE_NAME)
    {
        // Topics for the four MCUs
        topic_mcu1_ = "/torso_esp";
        // topic_mcu2_ = "/upper_arm_esp";
        // topic_mcu3_ = "/forearm_esp";
        // topic_mcu4_ = "/hand_esp";

        // MCU that provides pin data
        mcu_with_pins_ = 4;

        // Frame IDs
        mcu_frame_ids_[1] = "rpi_imu_link";
        // mcu_frame_ids_[2] = "upper_arm_link";
        // mcu_frame_ids_[3] = "forearm_link";
        // mcu_frame_ids_[4] = "hand_link";

        // Subscribers
        sub_mcu1_ = create_subscription<std_msgs::msg::Int32MultiArray>(
            topic_mcu1_, 10, std::bind(&RpiImuNode::callback_mcu1, this, _1));
        // sub_mcu2_ = create_subscription<std_msgs::msg::Int32MultiArray>(
        //     topic_mcu2_, 10, std::bind(&RpiImuNode::callback_mcu2, this, _1));
        // sub_mcu3_ = create_subscription<std_msgs::msg::Int32MultiArray>(
        //     topic_mcu3_, 10, std::bind(&RpiImuNode::callback_mcu3, this, _1));
        // sub_mcu4_ = create_subscription<std_msgs::msg::Int32MultiArray>(
        //     topic_mcu4_, 10, std::bind(&RpiImuNode::callback_mcu4, this, _1));

        // Publishers
        pub_imu_mcu1_ = create_publisher<sensor_msgs::msg::Imu>("/rpi_imu", 10);
        // pub_imu_mcu2_ = create_publisher<sensor_msgs::msg::Imu>("/upper_arm_imu_u", 10);
        // pub_imu_mcu3_ = create_publisher<sensor_msgs::msg::Imu>("/forearm_imu_u", 10);
        // pub_imu_mcu4_ = create_publisher<sensor_msgs::msg::Imu>rpi_imuhand_imu_u", 10);

        pub_controller_data_ = create_publisher<std_msgs::msg::Float32MultiArray>("/controller_data", 10);
    }

  private:
    void callback_mcu1(const std_msgs::msg::Int32MultiArray::SharedPtr msg) { process_array(msg, 1); }

    void callback_mcu2(const std_msgs::msg::Int32MultiArray::SharedPtr msg) { process_array(msg, 2); }

    void callback_mcu3(const std_msgs::msg::Int32MultiArray::SharedPtr msg) { process_array(msg, 3); }

    void callback_mcu4(const std_msgs::msg::Int32MultiArray::SharedPtr msg) { process_array(msg, 4); }

    void process_array(const std_msgs::msg::Int32MultiArray::SharedPtr msg, int mcu_number)
    {
        const auto &data = msg->data;
        if (data.size() < 9)
        {
            RCLCPP_WARN(this->get_logger(), "MCU %d data too short", mcu_number);
            return;
        }

        // Handle pin data if this MCU is the pin-data source
        if (mcu_number == mcu_with_pins_)
        {
            float controller_x = data[0] / 100.0f;
            float controller_y = data[1] / 100.0f;
            float button_pressed = static_cast<float>(data[2]);
            float button_volt_1 = data[3] / 100.0f;
            float button_volt_2 = data[4] / 100.0f;

            std_msgs::msg::Float32MultiArray pin_msg;
            pin_msg.data = {controller_x, controller_y, button_pressed, button_volt_1, button_volt_2};

            pub_controller_data_->publish(pin_msg);
            RCLCPP_DEBUG(this->get_logger(), "Published controller data from MCU %d", mcu_number);
        }

        // Quaternion
        float qx = data[5] / 10000.0f;
        float qy = data[6] / 10000.0f;
        float qz = data[7] / 10000.0f;
        float qw = data[8] / 10000.0f;

        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = now();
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
            break;
        // case 2:
        //     pub_imu_mcu2_->publish(imu_msg);
        //     break;
        // case 3:
        //     pub_imu_mcu3_->publish(imu_msg);
        //     break;
        // case 4:
        //     pub_imu_mcu4_->publish(imu_msg);
        //     brrpi_imu;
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
    rclcpp::spin(std::make_shared<teleop_tracking::RpiImuNode>());
    rclcpp::shutdown();
    return 0;
}
