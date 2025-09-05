#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace
{
static const std::string NODE_NAME = "metrics_analysis_node";
}

namespace teleop_tracking
{
// using std::placeholders::_1;

class MetricsAnalysisNode : public rclcpp::Node
{
  private:
    // TF2
    std::shared_ptr<tf2_ros::TransformListener> tfListener{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tfBuffer_;

    // Timer
    rclcpp::TimerBase::SharedPtr timer_;

    // Frames
    std::string worldFrame_, rawFrame_, compFrame_, headBaseFrame_;

    // Neutral samples
    bool haveNeutral_{false};
    double neutralRawX_{0.0}, neutralCompX_{0.0}, neutralYaw_{0.0};

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetNeutralSrv_;

  public:
    MetricsAnalysisNode() : Node(NODE_NAME)
    {
        // tf2 initialization
        tfBuffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_);

        worldFrame_ = this->declare_parameter<std::string>("world_frame", "operator_world");
        rawFrame_ = this->declare_parameter<std::string>("raw_frame", "controller_raw_world");
        compFrame_ = this->declare_parameter<std::string>("comp_frame", "controller_comp_frame");
        headBaseFrame_ = this->declare_parameter<std::string>("head_base_frame", "head_base");

        timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                                         std::bind(&MetricsAnalysisNode::timerCallback, this));

        RCLCPP_INFO(this->get_logger(), "%s successfully initialized", NODE_NAME.c_str());

        // Service to reset neutral
        resetNeutralSrv_ = this->create_service<std_srvs::srv::Trigger>(
            "reset_neutral",
            std::bind(&MetricsAnalysisNode::handleResetNeutral, this, std::placeholders::_1, std::placeholders::_2));
    }

  private:
    void timerCallback() { printImuHatTuning(); }

    void printImuHatTuning()
    {
        rclcpp::Time now = this->now();

        bool canRawTf = tfBuffer_->canTransform(worldFrame_, rawFrame_, tf2::TimePointZero);
        bool canCompTf = tfBuffer_->canTransform(worldFrame_, compFrame_, tf2::TimePointZero);
        bool canHeadBaseTf = tfBuffer_->canTransform(worldFrame_, compFrame_, tf2::TimePointZero);

        if (canRawTf && canCompTf && canHeadBaseTf)
        {
            auto raw = tfBuffer_->lookupTransform(worldFrame_, rawFrame_, tf2::TimePointZero);
            auto comp = tfBuffer_->lookupTransform(worldFrame_, compFrame_, tf2::TimePointZero);
            auto headBase = tfBuffer_->lookupTransform(worldFrame_, headBaseFrame_, tf2::TimePointZero);

            tf2::Quaternion headQ;
            tf2::fromMsg(headBase.transform.rotation, headQ);

            tf2::Matrix3x3 headRotationM(headQ);
            double roll, pitch, yaw;
            headRotationM.getRPY(roll, pitch, yaw);

            if (!haveNeutral_)
            {
                neutralRawX_ = raw.transform.translation.x;
                neutralCompX_ = comp.transform.translation.x;
                neutralYaw_ = yaw;
                haveNeutral_ = true;
                RCLCPP_INFO(this->get_logger(), "Captured neutral positions: raw=%.3f, comp=%.3f", neutralRawX_,
                            neutralCompX_);
                return;
            }

            double dxRaw = raw.transform.translation.x - neutralRawX_;
            double dxComp = comp.transform.translation.x - neutralCompX_;
            double dYaw = yaw - neutralYaw_;

            double percentage_improvement = ((std::abs(dxRaw) - std::abs(dxComp)) / std::abs(dxRaw)) * 100.0;

            RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 500,
                                 "HeadYaw=%.2f deg | Delta X_raw=%.3f m | DeltaX_comp=%.3f m | Improvement %.3f %%",
                                 dYaw * 180.0 / M_PI, dxRaw, dxComp, percentage_improvement);
        }
        else
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 1000,
                                 "Waiting for raw, comp controller, and head base frames...");
        }
    }

    // ros2 service call /reset_neutral std_srvs/srv/Trigger {}
    void handleResetNeutral(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                            std::shared_ptr<std_srvs::srv::Trigger::Response>)
    {
        haveNeutral_ = false;
    }
};
} // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<teleop_tracking::MetricsAnalysisNode>());
    rclcpp::shutdown();
    return 0;
}
