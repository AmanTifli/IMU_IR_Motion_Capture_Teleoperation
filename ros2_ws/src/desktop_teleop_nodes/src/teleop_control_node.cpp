#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <moveit_msgs/srv/servo_command_type.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// keyboard input detection
#include <atomic>
#include <chrono>
#include <fcntl.h>      // For fcntl()
#include <sys/select.h> // For select()
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace // file constants
{
static const std::string NODE_NAME = "teleop_control_node";
}

namespace teleop_tracking
{
using TransformStamped = geometry_msgs::msg::TransformStamped;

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

    // keyboard input detection
    std::atomic<bool> moveTriggerPressed_{false};
    std::thread triggerListenerThread_;
    const char TRIGGER_CHAR = ' ';
    const double MOVEMENT_SCALE_FACTOR = 1000.0;

  public:
    TeleopControlNode() : Node(NODE_NAME)
    {
        // params
        tfWorldFrame_ = this->declare_parameter<std::string>("world_frame", "operator_world");
        tfControllerFrame_ = this->declare_parameter<std::string>("controller_frame", "controller_tool_aligned");

        // tf2 initialization
        tfBuffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_);

        // publishers
        twistPublisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/servo_node/delta_twist_cmds", 10);

        // teleop trigger
        triggerListenerThread_ = std::thread(&TeleopControlNode::keyListener, this);

        // timers
        double cameraFps = 43.25;
        int periodMs = static_cast<int>(1000.0 / cameraFps);
        controllerReadTimer_ = this->create_wall_timer(std::chrono::milliseconds(periodMs),
                                                       std::bind(&TeleopControlNode::onReadControllerPose, this));

        RCLCPP_INFO(this->get_logger(), "Teleop Control Node initialzied");

        callServoCommandSwitchService();
    }

  private:
    void keyListener()
    {
        struct termios oldt, newt;
        tcgetattr(STDIN_FILENO, &oldt);
        newt = oldt;
        newt.c_lflag &= ~(ICANON | ECHO); // Non-canonical mode, no echo
        tcsetattr(STDIN_FILENO, TCSANOW, &newt);

        // Set stdin to non-blocking
        int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);

        while (rclcpp::ok())
        {
            fd_set set;
            struct timeval timeout;
            FD_ZERO(&set);
            FD_SET(STDIN_FILENO, &set);

            timeout.tv_sec = 0;
            timeout.tv_usec = 0;

            int rv = select(STDIN_FILENO + 1, &set, NULL, NULL, &timeout);
            if (rv > 0)
            {
                char c;
                if (read(STDIN_FILENO, &c, 1) > 0)
                {
                    if (c == TRIGGER_CHAR)
                    {
                        moveTriggerPressed_ = true;
                    }
                }
            }
            else
            {
                // Nothing pressed – if previously pressed, reset flag
                moveTriggerPressed_ = false;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(10)); // Prevent CPU hogging
        }

        // Restore terminal
        tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    }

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
            // TODO move the damn robot!
            RCLCPP_INFO(this->get_logger(), "MOVING THE DAMN ROBOT!");

            if (controllerFrame && lastControllerFrame_)
            {
                auto deltaTf = computeDeltaFromTfMsg(*lastControllerFrame_, *controllerFrame);
                double deltaX = deltaTf.transform.translation.x;
                double deltaY = deltaTf.transform.translation.y;
                double deltaZ = deltaTf.transform.translation.z;

                RCLCPP_INFO(this->get_logger(), "Moving the robot X: %f Y: %f Z: %f", deltaX, deltaY, deltaZ);

                auto twistMsg = geometry_msgs::msg::TwistStamped();
                twistMsg.header.stamp = this->get_clock()->now();
                twistMsg.header.frame_id = "tool0";

                double moveX = deltaX * MOVEMENT_SCALE_FACTOR;
                double moveY = deltaY * MOVEMENT_SCALE_FACTOR;
                double moveZ = deltaZ * MOVEMENT_SCALE_FACTOR;

                twistMsg.twist.linear.x = moveX;
                twistMsg.twist.linear.y = moveY;
                twistMsg.twist.linear.z = moveZ;

                twistMsg.twist.angular.x = 0.0;
                twistMsg.twist.angular.x = 0.0;
                twistMsg.twist.angular.x = 0.0;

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
};
} // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<teleop_tracking::TeleopControlNode>());
    rclcpp::shutdown();
    return 0;
}
