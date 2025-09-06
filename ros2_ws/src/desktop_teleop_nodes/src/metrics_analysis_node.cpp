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
    double neutralRawX_{0.0}, neutralRawY_{0.0}, neutralRawZ_{0.0};
    double neutralCompX_{0.0}, neutralCompY_{0.0}, neutralCompZ_{0.0};
    double neutralRoll_{0.0}, neutralPitch_{0.0}, neutralYaw_{0.0};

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
                neutralRawY_ = raw.transform.translation.y;
                neutralRawZ_ = raw.transform.translation.z;

                neutralCompX_ = comp.transform.translation.x;
                neutralCompY_ = comp.transform.translation.y;
                neutralCompZ_ = comp.transform.translation.z;

                neutralRoll_ = roll;
                neutralPitch_ = pitch;
                neutralYaw_ = yaw;

                haveNeutral_ = true;
                RCLCPP_INFO(this->get_logger(), "Captured neutral positions: raw=%.3f, comp=%.3f", neutralRawX_,
                            neutralCompX_);

                RCLCPP_INFO(this->get_logger(),
                            "Captured neutral:\n"
                            "  Raw    [X=%.3f, Y=%.3f, Z=%.3f]\n"
                            "  Comp   [X=%.3f, Y=%.3f, Z=%.3f]\n"
                            "  HeadRPY [Roll=%.2f°, Pitch=%.2f°, Yaw=%.2f°]",
                            neutralRawX_, neutralRawY_, neutralRawZ_, neutralCompX_, neutralCompY_, neutralCompZ_,
                            neutralRoll_ * 180.0 / M_PI, neutralPitch_ * 180.0 / M_PI, neutralYaw_ * 180.0 / M_PI);
                return;
            }

            // Raw deltas
            double dxRaw = raw.transform.translation.x - neutralRawX_;
            double dyRaw = raw.transform.translation.y - neutralRawY_;
            double dzRaw = raw.transform.translation.z - neutralRawZ_;

            // Comp deltas
            double dxComp = comp.transform.translation.x - neutralCompX_;
            double dyComp = comp.transform.translation.y - neutralCompY_;
            double dzComp = comp.transform.translation.z - neutralCompZ_;

            // Norms (total displacement)
            double normRaw = std::sqrt(dxRaw * dxRaw + dyRaw * dyRaw + dzRaw * dzRaw);
            double normComp = std::sqrt(dxComp * dxComp + dyComp * dyComp + dzComp * dzComp);

            // neutral RPY
            double dRoll = roll - neutralRoll_;
            double dPitch = pitch - neutralPitch_;
            double dYaw = yaw - neutralYaw_;

            // Improvements
            auto improvement = [](double raw, double comp)
            { return (std::abs(raw) > 1e-6) ? ((std::abs(raw) - std::abs(comp)) / std::abs(raw)) * 100.0 : 0.0; };
            double impX = improvement(dxRaw, dxComp);
            double impY = improvement(dyRaw, dyComp);
            double impZ = improvement(dzRaw, dzComp);
            double impNorm = improvement(normRaw, normComp);

            RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 500,
                                 "Head [dR=%.2f dP=%.2f dY=%.2f deg] | "
                                 "dX raw=%.3f comp=%.3f (%.1f%%) | "
                                 "dY raw=%.3f comp=%.3f (%.1f%%) | "
                                 "dZ raw=%.3f comp=%.3f (%.1f%%) | "
                                 "Norm raw=%.3f comp=%.3f (%.1f%%)",
                                 dRoll * 180.0 / M_PI, dPitch * 180.0 / M_PI, dYaw * 180.0 / M_PI, dxRaw, dxComp, impX,
                                 dyRaw, dyComp, impY, dzRaw, dzComp, impZ, normRaw, normComp, impNorm);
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
