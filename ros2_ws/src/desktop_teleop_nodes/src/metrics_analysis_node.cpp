#include "teleop_messages/msg/faessler_profiling.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/u_int64.hpp>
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
using std::placeholders::_1;
using FaesslerProfilingMsg = teleop_messages::msg::FaesslerProfiling;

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
    double neutralHeadRoll_{0.0}, neutralHeadPitch_{0.0}, neutralHeadYaw_{0.0};
    double neutralRawRoll_{0.0}, neutralCompRoll_{0.0};

    // services
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetNeutralSrv_;

    // moving averages
    std::vector<float> ledPoseFpsList_;
    std::vector<float> maskProcessingMsList_;
    std::vector<float> contoursMsList_;
    std::vector<float> centroidsMsList_;
    std::vector<float> correspondenceLKMsList_;
    std::vector<float> correspondenceBruteForceList_;
    std::vector<float> solvePnPMsList_;
    std::vector<float> totalUpdateMsList_;
    size_t countUseRoi_;
    size_t countUseLk_;
    size_t countUseFaesslerCorr_;
    size_t countPnPSuccess_;

    // subscribers
    rclcpp::Subscription<FaesslerProfilingMsg>::SharedPtr faesslerProfilingSubscriber_;

    // publishers
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ledPoseFpsPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr maskProcessingPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr contoursPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr centroidsPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr correspondenceLKPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr correspondenceBruteForcePub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr correspondenceRatioPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr solvePnPPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr totalUpdatePub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr useRoiPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr useLkPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr useFaesslerCorrPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr pnpSuccessPub_;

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

        // Subscribers
        faesslerProfilingSubscriber_ = this->create_subscription<FaesslerProfilingMsg>(
            "/rpi_faessler/profiling", 10, std::bind(&MetricsAnalysisNode::faesslerProfilingMsgCallback, this, _1));

        // Publishers
        ledPoseFpsPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/led_pose_fps_avg", 10);
        maskProcessingPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/mask_processing_avg", 10);
        contoursPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/contours_avg", 10);
        centroidsPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/centroids_avg", 10);
        correspondenceLKPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/correspondence_lk_avg", 10);
        correspondenceBruteForcePub_ =
            this->create_publisher<std_msgs::msg::Float32>("metrics/correspondence_bruteforce_avg", 10);
        correspondenceRatioPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/correspondence_ratio", 10);
        solvePnPPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/solve_pnp_avg", 10);
        totalUpdatePub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/total_update_avg", 10);

        useRoiPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/use_roi_count", 10);
        useLkPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/use_lk_count", 10);
        useFaesslerCorrPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/use_faessler_corr_count", 10);
        pnpSuccessPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/pnp_success_count", 10);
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

            // --- controller orientation ---
            tf2::Quaternion rawQ, compQ;
            tf2::fromMsg(raw.transform.rotation, rawQ);
            tf2::fromMsg(comp.transform.rotation, compQ);
            tf2::Matrix3x3 rawM(rawQ), compM(compQ);
            double rawR, rawP, rawY;
            double compR, compP, compY;
            rawM.getRPY(rawR, rawP, rawY);
            compM.getRPY(compR, compP, compY);

            // --- head orientation ---
            tf2::Quaternion headQ;
            tf2::fromMsg(headBase.transform.rotation, headQ);

            tf2::Matrix3x3 headRotationM(headQ);
            double headRoll, headPitch, headYaw;
            headRotationM.getRPY(headRoll, headPitch, headYaw);

            if (!haveNeutral_)
            {
                neutralRawX_ = raw.transform.translation.x;
                neutralRawY_ = raw.transform.translation.y;
                neutralRawZ_ = raw.transform.translation.z;
                neutralRawRoll_ = rawR;

                neutralCompX_ = comp.transform.translation.x;
                neutralCompY_ = comp.transform.translation.y;
                neutralCompZ_ = comp.transform.translation.z;
                neutralCompRoll_ = compR;

                neutralHeadRoll_ = headRoll;
                neutralHeadPitch_ = headPitch;
                neutralHeadYaw_ = headYaw;

                haveNeutral_ = true;
                RCLCPP_INFO(this->get_logger(), "Captured neutral positions: raw=%.3f, comp=%.3f", neutralRawX_,
                            neutralCompX_);

                RCLCPP_INFO(this->get_logger(),
                            "Captured neutral:\n"
                            "  Raw    [X=%.3f, Y=%.3f, Z=%.3f]\n"
                            "  Comp   [X=%.3f, Y=%.3f, Z=%.3f]\n"
                            "  HeadRPY [Roll=%.2f°, Pitch=%.2f°, Yaw=%.2f°]",
                            neutralRawX_, neutralRawY_, neutralRawZ_, neutralCompX_, neutralCompY_, neutralCompZ_,
                            neutralHeadRoll_ * 180.0 / M_PI, neutralHeadPitch_ * 180.0 / M_PI,
                            neutralHeadYaw_ * 180.0 / M_PI);
                return;
            }

            // Raw deltas
            double dxRaw = raw.transform.translation.x - neutralRawX_;
            double dyRaw = raw.transform.translation.y - neutralRawY_;
            double dzRaw = raw.transform.translation.z - neutralRawZ_;
            double dRollRaw = rawR - neutralRawRoll_;

            // Comp deltas
            double dxComp = comp.transform.translation.x - neutralCompX_;
            double dyComp = comp.transform.translation.y - neutralCompY_;
            double dzComp = comp.transform.translation.z - neutralCompZ_;
            double dRollComp = compR - neutralCompRoll_;

            // Norms (total displacement)
            double normRaw = std::sqrt(dxRaw * dxRaw + dyRaw * dyRaw + dzRaw * dzRaw);
            double normComp = std::sqrt(dxComp * dxComp + dyComp * dyComp + dzComp * dzComp);

            // neutral RPY
            double dRoll = headRoll - neutralHeadRoll_;
            double dPitch = headPitch - neutralHeadPitch_;
            double dYaw = headYaw - neutralHeadYaw_;

            // Improvements
            auto improvement = [](double raw, double comp)
            { return (std::abs(raw) > 1e-6) ? ((std::abs(raw) - std::abs(comp)) / std::abs(raw)) * 100.0 : 0.0; };
            double impX = improvement(dxRaw, dxComp);
            double impY = improvement(dyRaw, dyComp);
            double impZ = improvement(dzRaw, dzComp);
            double impRoll = improvement(dRollRaw, dRollComp);
            double impNorm = improvement(normRaw, normComp);

            RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 500,
                                 "Head [dR=%.2f dP=%.2f dY=%.2f deg] | "
                                 "Ctrl Roll=%.2f deg | "
                                 "dX raw=%.3f comp=%.3f (%.1f%%) | "
                                 "dY raw=%.3f comp=%.3f (%.1f%%) | "
                                 "dZ raw=%.3f comp=%.3f (%.1f%%) | "
                                 "Roll raw=%.2f comp=%.2f (%.1f%%) deg | "
                                 "Norm raw=%.3f comp=%.3f (%.1f%%)",
                                 dRoll * 180.0 / M_PI,     // head roll
                                 dPitch * 180.0 / M_PI,    // head pitch
                                 dYaw * 180.0 / M_PI,      // head yaw
                                 dRollComp * 180.0 / M_PI, // <--- Ctrl Roll=%.2f deg
                                 dxRaw, dxComp, impX, dyRaw, dyComp, impY, dzRaw, dzComp, impZ, dRollRaw * 180.0 / M_PI,
                                 dRollComp * 180.0 / M_PI, impRoll, normRaw, normComp, impNorm);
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

    void faesslerProfilingMsgCallback(const FaesslerProfilingMsg::SharedPtr msg)
    {
        // get data from msg
        float maskProcessingMs = msg->mask_processing_ms;
        float contoursMs = msg->contours_ms;
        float centroidsMs = msg->centroids_ms;
        float correspondecesLkMs = msg->correspondences_lk_ms;
        float bruteForceCorrespondenceMs = msg->brute_force_correspondence_ms;
        float solvePnpMs = msg->solve_pnp_ms;
        float totalUpdateMs = msg->total_update_ms;
        bool useRoi = msg->use_roi;
        bool useLk = msg->use_lk;
        bool useFaesslerCorr = msg->use_faessler_corr;
        bool pnpSuccess = msg->pnp_success;

        // push to lists if valid
        if (maskProcessingMs > 0.0f)
            maskProcessingMsList_.push_back(maskProcessingMs);

        if (contoursMs > 0.0f)
            contoursMsList_.push_back(contoursMs);

        if (centroidsMs > 0.0f)
            centroidsMsList_.push_back(centroidsMs);

        if (correspondecesLkMs > 0.0f)
            correspondenceLKMsList_.push_back(correspondecesLkMs);

        if (bruteForceCorrespondenceMs > 0.0f)
            correspondenceBruteForceList_.push_back(bruteForceCorrespondenceMs);

        if (solvePnpMs > 0.0f)
            solvePnPMsList_.push_back(solvePnpMs);

        if (totalUpdateMs > 0.0f)
            totalUpdateMsList_.push_back(totalUpdateMs);

        // count booleans
        if (useRoi)
            ++countUseRoi_;

        if (useLk)
            ++countUseLk_;

        if (useFaesslerCorr)
            ++countUseFaesslerCorr_;

        if (pnpSuccess)
            ++countPnPSuccess_;

        publishFaesslerProfiling();
    }

    void publishFaesslerProfiling()
    {
        auto publishAvg = [](auto &pub, const std::vector<float> &data)
        {
            if (!data.empty())
            {
                float sum = std::accumulate(data.begin(), data.end(), 0.0f);
                float avg = sum / static_cast<float>(data.size());
                std_msgs::msg::Float32 msg;
                msg.data = avg;
                pub->publish(msg);
            }
        };

        auto publishCount = [](auto &pub, size_t count)
        {
            std_msgs::msg::UInt64 msg;
            msg.data = static_cast<uint64_t>(count);
            pub->publish(msg);
        };

        publishAvg(ledPoseFpsPub_, ledPoseFpsList_);
        publishAvg(maskProcessingPub_, maskProcessingMsList_);
        publishAvg(contoursPub_, contoursMsList_);
        publishAvg(centroidsPub_, centroidsMsList_);
        publishAvg(correspondenceLKPub_, correspondenceLKMsList_);
        publishAvg(correspondenceBruteForcePub_, correspondenceBruteForceList_);
        publishAvg(solvePnPPub_, solvePnPMsList_);
        publishAvg(totalUpdatePub_, totalUpdateMsList_);

        publishCount(useRoiPub_, countUseRoi_);
        publishCount(useLkPub_, countUseLk_);
        publishCount(useFaesslerCorrPub_, countUseFaesslerCorr_);
        publishCount(pnpSuccessPub_, countPnPSuccess_);

        // publish ratios
        std_msgs::msg::Float32 msg;
        float lk_vs_bruteforce = static_cast<float>(countUseLk_) /
                                 (static_cast<float>(countUseLk_) + static_cast<float>(countUseFaesslerCorr_));
        msg.data = lk_vs_bruteforce;
        correspondenceRatioPub_->publish(msg);

        RCLCPP_INFO_ONCE(this->get_logger(), "Publishing Faessler metrics...");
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
