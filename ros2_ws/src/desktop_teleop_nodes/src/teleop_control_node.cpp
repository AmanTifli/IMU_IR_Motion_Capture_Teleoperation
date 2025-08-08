#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32.hpp"
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>

namespace // constants
{
static const std::string NODE_NAME = "led_debug_node";
static const std::string RPI_POSE_TOPIC = "/rpi_led/pose";
static const std::string RPI_TWIST_TOPIC = "/rpi_led/delta_twist";
static const std::string RPI_REPROJECTION_ERR_TOPIC = "/rpi_led/reprojection_error";
static const std::string RPI_HAT_IMU_TOPIC = "/rpi_imu/hat_imu";
}; // namespace

namespace teleop_tracking
{
using std::placeholders::_1;

class TeleopControlNode : public rclcpp::Node
{
  private:
    // subscribers for IR-LED messages
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr ledTwistSubscriber_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr ledPoseSubscriber_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr ledReprojectionErrorSubscriber_;

    // subscrubers for IMU messages
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuMessageSubscriber_;

  public:
    TeleopControlNode() : rclcpp::Node(NODE_NAME)
    {
        // initialize subscribers
        ledTwistSubscriber_ = create_subscription<geometry_msgs::msg::TwistStamped>(
            RPI_TWIST_TOPIC, 10, std::bind(&TeleopControlNode::ledTwistMsgCallback, this, _1));
        ledPoseSubscriber_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            RPI_POSE_TOPIC, 10, std::bind(&TeleopControlNode::ledTwistMsgCallback, this, _1));
        ledReprojectionErrorSubscriber_ = create_subscription<std_msgs::msg::Float32>(
            RPI_REPROJECTION_ERR_TOPIC, 10, std::bind(&TeleopControlNode::ledReprojectionErrorMsgCallback, this, _1));
        imuMessageSubscriber_ = create_subscription<sensor_msgs::msg::Imu>(
            RPI_REPROJECTION_ERR_TOPIC, 10, std::bind(&TeleopControlNode::imuHatMSgCallback, this, _1));
    }

  private:
    void ledTwistMsgCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {}

    void ledPoseMsgCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {}
    void ledReprojectionErrorMsgCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {}
    void imuHatMSgCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {}
};
} // namespace teleop_tracking
