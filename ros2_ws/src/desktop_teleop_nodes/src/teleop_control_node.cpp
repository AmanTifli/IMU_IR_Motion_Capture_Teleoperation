#include "std_msgs/msg/u_int32.hpp"
#include "teleop_messages/msg/controller_pressed.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <moveit_msgs/srv/servo_command_type.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace // file constants
{
static const std::string NODE_NAME = "teleop_control_node";
}

namespace teleop_tracking
{
using TransformStamped = geometry_msgs::msg::TransformStamped;
using ControllerPressedMsg = teleop_messages::msg::ControllerPressed;
using std::placeholders::_1;

enum ControlMode
{
    DepthAndOrientation,
    Painting,
    Unconstrained,
};

class TeleopControlNode : public rclcpp::Node
{
  private:
    std::string tfWorldFrame_;
    std::string tfControllerFrame_;
    std::shared_ptr<tf2_ros::TransformListener> tfListener{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
    rclcpp::TimerBase::SharedPtr controllerReadTimer_;
    std::optional<TransformStamped> lastControllerFrame_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twistPublisher_;
    rclcpp::Client<moveit_msgs::srv::ServoCommandType>::SharedPtr client_;

    // control input detection
    std::string buttonPressedTopic_;
    bool moveTriggerPressed_{false};
    rclcpp::Subscription<ControllerPressedMsg>::SharedPtr controllerPressedSubscriber_;

    // movement scaling
    double translationScaleFactor_;
    double rotationScaleFactor_;

    // movement modes
    ControlMode controlMode_ = DepthAndOrientation;

    // services
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr activatePaintingService_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr activateDepthAndOrientationService_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr activateUnconstrainedService_;

    // paint control mode publisher
    rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr paintingModePub_;
    rclcpp::TimerBase::SharedPtr paintingModePubTimer_;

  public:
    TeleopControlNode() : Node(NODE_NAME)
    {
        // params
        tfWorldFrame_ = this->declare_parameter<std::string>("world_frame", "operator_world");
        tfControllerFrame_ = this->declare_parameter<std::string>("controller_frame", "controller_tool_aligned");
        buttonPressedTopic_ = this->declare_parameter<std::string>("button_pressed_topic", "/rpi_button/pressed");
        translationScaleFactor_ = this->declare_parameter<double>("translation_scale_factor", 1000.0);
        rotationScaleFactor_ = this->declare_parameter<double>("rotation_scale_factor", 1.0);

        // tf2 initialization
        tfBuffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_);

        // publishers
        twistPublisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/servo_node/delta_twist_cmds", 10);
        paintingModePub_ = this->create_publisher<std_msgs::msg::UInt32>("/control_node/painting_mode", 10);

        // subscibers
        controllerPressedSubscriber_ = this->create_subscription<teleop_messages::msg ::ControllerPressed>(
            buttonPressedTopic_, rclcpp::SensorDataQoS(),
            std::bind(&TeleopControlNode::onControllerButtonMsg, this, _1));

        // Services
        activatePaintingService_ = this->create_service<std_srvs::srv::Trigger>(
            "teleopctl_paint", std::bind(&TeleopControlNode::activatePaintingControlCallback, this,
                                         std::placeholders::_1, std::placeholders::_2));
        activateDepthAndOrientationService_ = this->create_service<std_srvs::srv::Trigger>(
            "teleopctl_depth", std::bind(&TeleopControlNode::activateDepthControlCallback, this, std::placeholders::_1,
                                         std::placeholders::_2));
        activateUnconstrainedService_ = this->create_service<std_srvs::srv::Trigger>(
            "teleopctl_free", std::bind(&TeleopControlNode::activateUnconstrainedControlCallback, this,
                                        std::placeholders::_1, std::placeholders::_2));

        // timers
        double cameraFps = 60; // double actual FPS
        int periodMs = static_cast<int>(1000.0 / cameraFps);
        controllerReadTimer_ = this->create_wall_timer(std::chrono::milliseconds(periodMs),
                                                       std::bind(&TeleopControlNode::onReadControllerPose, this));
        paintingModePubTimer_ = this->create_wall_timer(
            std::chrono::milliseconds(250), std::bind(&TeleopControlNode::publishPaintingControlMode, this));

        RCLCPP_INFO(this->get_logger(), "Teleop Control Node initialzied");

        // enable twist command type
        callServoCommandSwitchService();
    }

  private:
    void callServoCommandSwitchService()
    {
        client_ = this->create_client<moveit_msgs::srv::ServoCommandType>("/servo_node/switch_command_type");

        // Wait for service
        if (!client_->wait_for_service(std::chrono::seconds(5)))
        {
            RCLCPP_ERROR(this->get_logger(), "Service not available!");
            return;
        }

        auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
        request->command_type = 1; // 1 = TWIST, 0 = JOINT_JOG

        auto future = client_->async_send_request(
            request,
            [this](rclcpp::Client<moveit_msgs::srv::ServoCommandType>::SharedFuture response)
            {
                if (response.get()->success)
                    RCLCPP_INFO(this->get_logger(), "Switched servo command type successfully.");
                else
                    RCLCPP_WARN(this->get_logger(), "Failed to switch servo command type.");
            });
    }

    void onReadControllerPose()
    {
        std::optional<TransformStamped> controllerFrame;
        bool canTf = tfBuffer_->canTransform(tfWorldFrame_, tfControllerFrame_, tf2::TimePointZero);

        if (canTf)
        {
            controllerFrame = tfBuffer_->lookupTransform(tfWorldFrame_, tfControllerFrame_, tf2::TimePointZero);
        }

        if (moveTriggerPressed_)
        {
            if (controllerFrame && lastControllerFrame_)
            {
                rclcpp::Time t_current(controllerFrame->header.stamp);
                rclcpp::Time t_last(lastControllerFrame_->header.stamp);
                rclcpp::Duration dt = t_current - t_last;
                double dtSec = dt.seconds();
                if (dtSec <= 0.0)
                {
                    dtSec = 1e-3; // avoid divide-by-zero, assume 1ms
                }

                auto deltaTf = computeDeltaFromTfMsg(*lastControllerFrame_, *controllerFrame);
                double deltaX = deltaTf.transform.translation.x;
                double deltaY = deltaTf.transform.translation.y;
                double deltaZ = deltaTf.transform.translation.z;

                auto twistMsg = geometry_msgs::msg::TwistStamped();
                twistMsg.header.stamp = this->get_clock()->now();
                twistMsg.header.frame_id = "tool0";

                double moveX = (deltaX / dtSec) * translationScaleFactor_;
                double moveY = (deltaY / dtSec) * translationScaleFactor_;
                double moveZ = (deltaZ / dtSec) * translationScaleFactor_;

                // calculate rotation velocities
                tf2::Quaternion qDelta;
                tf2::fromMsg(deltaTf.transform.rotation, qDelta);
                qDelta.normalize();

                tf2::Vector3 deltaAxis = qDelta.getAxis();
                double angle = qDelta.getAngle();
                double deltaAngularVel = angle / dtSec;

                // command depends on control mode
                if (controlMode_ == Unconstrained)
                {
                    twistMsg.twist.linear.x = moveX;
                    twistMsg.twist.linear.y = moveY;
                    twistMsg.twist.linear.z = moveZ;
                    twistMsg.twist.angular.x = deltaAxis.x() * deltaAngularVel * rotationScaleFactor_;
                    twistMsg.twist.angular.y = deltaAxis.y() * deltaAngularVel * rotationScaleFactor_;
                    twistMsg.twist.angular.z = deltaAxis.z() * deltaAngularVel * rotationScaleFactor_;
                }
                else if (controlMode_ == DepthAndOrientation)
                {
                    twistMsg.twist.linear.z = moveZ;
                    twistMsg.twist.angular.x = deltaAxis.x() * deltaAngularVel * rotationScaleFactor_;
                    twistMsg.twist.angular.y = deltaAxis.y() * deltaAngularVel * rotationScaleFactor_;
                    twistMsg.twist.angular.z = deltaAxis.z() * deltaAngularVel * rotationScaleFactor_;
                }
                else if (controlMode_ == Painting)
                {
                    twistMsg.twist.linear.x = moveX;
                    twistMsg.twist.linear.y = moveY;
                }

                twistPublisher_->publish(twistMsg);
            }
            else
            {
                if (!controllerFrame)
                    RCLCPP_INFO(this->get_logger(), "Missing current controller frame!");
                if (!lastControllerFrame_)
                    RCLCPP_INFO(this->get_logger(), "Missing last controller frame!");
            }
        }

        lastControllerFrame_ = controllerFrame;
    }

    void onControllerButtonMsg(const ControllerPressedMsg::SharedPtr msg)
    {
        moveTriggerPressed_ = msg->is_pressed;

        if (moveTriggerPressed_)
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *(this->get_clock()), 2000,
                                 "Received teleop command, moving robot...");
        }
    }

    // Compute delta transform between two TransformStamped
    geometry_msgs::msg::TransformStamped computeDeltaFromTfMsg(const geometry_msgs::msg::TransformStamped &last,
                                                               const geometry_msgs::msg::TransformStamped &current)
    {
        // Convert ROS message to tf2::Transform
        tf2::Transform tf_last, tf_current;
        tf2::fromMsg(last.transform, tf_last);
        tf2::fromMsg(current.transform, tf_current);

        // Compute relative transform: T_delta = T_last^-1 * T_current
        tf2::Transform tfDelta = tf_last.inverseTimes(tf_current);

        // Convert back to ROS message
        geometry_msgs::msg::TransformStamped delta_msg;
        delta_msg.header.stamp = current.header.stamp;
        delta_msg.header.frame_id = last.header.frame_id; // or pick what makes sense
        delta_msg.child_frame_id = "controller_delta";    // name for your delta

        delta_msg.transform = tf2::toMsg(tfDelta);

        return delta_msg;
    }

    void publishPaintingControlMode()
    {
        long controlModeId;

        switch (controlMode_)
        {
        case DepthAndOrientation:
            controlModeId = 0;
            break;
        case Painting:
            controlModeId = 1;
            break;
        default:
            controlModeId = 2;
        }

        std_msgs::msg::UInt32 idMsg;
        idMsg.data = controlModeId;
        paintingModePub_->publish(idMsg);
    }

    // -------------------- Services -----------------------------
    void activatePaintingControlCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                         std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {
        controlMode_ = Painting;
        resp->message = "Control mode: PAINTING";
    }
    void activateDepthControlCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                      std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {
        controlMode_ = DepthAndOrientation;
        resp->message = "Control mode: DEPTH AND ORIENTATION";
    }
    void activateUnconstrainedControlCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                              std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {
        controlMode_ = Unconstrained;
        resp->message = "Control mode: UNCONSTRAINED";
    }
};
} // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<teleop_tracking::TeleopControlNode>());
    rclcpp::shutdown();
    return 0;
}
