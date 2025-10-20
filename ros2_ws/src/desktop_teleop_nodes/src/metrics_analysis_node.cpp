#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "teleop_messages/msg/compensation_metrics.hpp"
#include "teleop_messages/msg/controller_pose.hpp"
#include "teleop_messages/msg/controller_pressed.hpp"
#include "teleop_messages/msg/faessler_profiling.hpp"
#include "teleop_messages/msg/led_pose_profiling.hpp"
#include "teleop_messages/msg/pose_rpy.hpp"
#include "teleop_messages/msg/pose_stats.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <limits>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/u_int64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace
{
static const std::string NODE_NAME = "metrics_analysis_node";
const size_t POSE_HISTORY_WINDOW = 200;
const size_t MIN_LED_DETECTIONS = 4;
const size_t MAX_LED_DETECTIONS = 5;
} // namespace

namespace teleop_tracking
{

struct PoseStats
{
    float meanX, meanY, meanZ;
    float meanRoll, meanPitch, meanYaw;
    float stdX, stdY, stdZ;
    float stdRoll, stdPitch, stdYaw;
    float stdTranslation, stdRotation;
};

using std::placeholders::_1;
using LedPoseProfilingMsg = teleop_messages::msg::LedPoseProfiling;
using FaesslerProfilingMsg = teleop_messages::msg::FaesslerProfiling;
using ControllerPoseMsg = teleop_messages::msg::ControllerPose;
using PoseRPYMsg = teleop_messages::msg::PoseRPY;
using PoseStatsMsg = teleop_messages::msg::PoseStats;
using CompensationMetricsMsg = teleop_messages::msg::CompensationMetrics;
using ControllerPressedMsg = teleop_messages::msg::ControllerPressed;
using RvizMarkerMsg = visualization_msgs::msg::Marker;

class MetricsAnalysisNode : public rclcpp::Node
{
  private:
    // TF2
    std::shared_ptr<tf2_ros::TransformListener> tfListener{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tfBuffer_;

    // Timer
    rclcpp::TimerBase::SharedPtr timer100Ms_;
    rclcpp::TimerBase::SharedPtr timer23Ms_;
    rclcpp::TimerBase::SharedPtr timer10Ms_;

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
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetMetricsSrv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stopRecordingMetricsSrv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr togglePaintingSrv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clearPaintingSrv_;

    // ---- moving averages ----
    // Led pose profiling
    std::vector<float> readTimeList_;
    std::vector<float> trackingTimeList_;
    std::vector<float> publishTimeList_;
    std::vector<float> ledTotalTimeList_;
    std::vector<float> effectiveFpsList_;
    size_t countPoseMsgSuccess_;
    size_t countPoseMsgFail_;

    // Faessler profiling
    std::vector<float> maskProcessingMsList_;
    std::vector<float> contoursMsList_;
    std::vector<float> correspondenceVelMsList_;
    std::vector<float> correspondenceBruteForceList_;
    std::vector<float> solvePnPMsList_;
    std::vector<float> totalUpdateMsList_;
    std::vector<float> reprojectionErrorList_;
    size_t countUseRoi_;
    size_t countUseVel_;
    size_t countUseFaesslerCorr_;
    size_t countPnPSuccess_;
    size_t countPnPFail_;
    std::vector<size_t> contoursCountList_;
    std::vector<size_t> detectionsCountList_;
    std::vector<double> adaptiveThresholdList_;

    // contour recovery (Faessler profiling)
    size_t recoverToMinDetCount_; //< ticks until we get min detections again
    size_t recoverToMaxDetCount_; //< ticks until we get max dtections again
    // --- state for min detection recovery (4 LEDs) ---
    bool inOcclusionMin_ = false;
    bool waitingForRecoveryMin_ = false;
    // --- state for max detection recovery (5 LEDs) ---
    bool inOcclusionMax_ = false;
    bool waitingForRecoveryMax_ = false;

    // pose
    std::vector<PoseRPYMsg> opticalPoseHistory_;
    std::vector<PoseRPYMsg> tfPoseHistory_;
    std::vector<float> ledStdDevTranslHistory_;
    std::vector<float> ledStdDevRotationHistory_;
    std::vector<float> tfStdDevTranslHistory_;
    std::vector<float> tfStdDevRotationHistory_;

    // ---- subscribers ----
    rclcpp::Subscription<LedPoseProfilingMsg>::SharedPtr ledPoseProfilingSubscriber_;
    rclcpp::Subscription<FaesslerProfilingMsg>::SharedPtr faesslerProfilingSubscriber_;
    rclcpp::Subscription<ControllerPoseMsg>::SharedPtr opticalPoseSubscriber_; //< raw pose from rpi node
    rclcpp::Subscription<ControllerPressedMsg>::SharedPtr controllerPressedSubscriber_;

    // ---- publishers ----
    // Faessler
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr maskProcessingPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr contoursMsPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr correspondenceVelPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr correspondenceBruteForcePub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr correspondenceRatioPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr solvePnPPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr totalUpdatePub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr useRoiPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr useVelPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr useFaesslerCorrPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr pnpSuccessPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr pnpFailPub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr paintGunOnPub_;

    // contour recovery
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr recoverToMinDetPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr recoverToMaxDetPub_;

    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr contoursCountPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr detectionsCountPub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr adaptiveThresholdPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr reprErrorAvgPub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr reprErrorStdDevPub_;

    // Rpi LED Node
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr videoReadTimePub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr trackingTimePub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr publishTimePub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ledTotalTimePub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ledPoseFpsPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr poseSuccessPub_;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr poseFailPub_;
    // poses
    rclcpp::Publisher<PoseRPYMsg>::SharedPtr opticalPosePub_;
    rclcpp::Publisher<PoseRPYMsg>::SharedPtr tfPosePub_;
    rclcpp::Publisher<PoseRPYMsg>::SharedPtr tool0Pub_;
    rclcpp::Publisher<PoseStatsMsg>::SharedPtr opticalPoseStatsPub_;
    rclcpp::Publisher<PoseStatsMsg>::SharedPtr tfPoseStatsPub_;

    // CompensationMetrics
    rclcpp::Publisher<CompensationMetricsMsg>::SharedPtr headCompMetricsPub_;

    // recording control
    bool isRecording_ = true;

    // painting control
    bool isPainting_ = false;
    bool isControllerPressed_ = false;

    // Rviz Marker Drawing
    rclcpp::Publisher<RvizMarkerMsg>::SharedPtr teleopMarkerPub_;
    rclcpp::Publisher<RvizMarkerMsg>::SharedPtr rawMarkerPub_;
    std::vector<geometry_msgs::msg::Point> rvizMarkerTrajectory_;
    std::vector<geometry_msgs::msg::Point> rvizRawMarkerTrajectory_;

    // teleop button to movement latency
    bool buttonPreviouslyPressed_ = false;
    bool latencyStartCaptured_ = false;
    rclcpp::Time pressTimestamp_;
    rclcpp::Time firstTool0MoveTimestamp_;
    bool tool0HasMoved_ = false;
    geometry_msgs::msg::Transform lastTool0Transform_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr teleopLatencyPub_;

  public:
    MetricsAnalysisNode() : Node(NODE_NAME)
    {
        // tf2 initialization
        tfBuffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_);

        worldFrame_ = this->declare_parameter<std::string>("world_frame", "world");
        rawFrame_ = this->declare_parameter<std::string>("raw_frame", "controller_raw_world");
        compFrame_ = this->declare_parameter<std::string>("comp_frame", "controller_comp_frame");
        headBaseFrame_ = this->declare_parameter<std::string>("head_base_frame", "head_base");

        timer100Ms_ = this->create_wall_timer(std::chrono::milliseconds(33),
                                              std::bind(&MetricsAnalysisNode::timer33MsCallback, this));
        timer23Ms_ = this->create_wall_timer(std::chrono::milliseconds(23),
                                             std::bind(&MetricsAnalysisNode::timer23MsCallback, this));
        timer10Ms_ = this->create_wall_timer(std::chrono::milliseconds(23),
                                             std::bind(&MetricsAnalysisNode::timer10MsCallback, this));

        RCLCPP_INFO(this->get_logger(), "%s successfully initialized", NODE_NAME.c_str());

        // Service to reset neutral
        resetNeutralSrv_ = this->create_service<std_srvs::srv::Trigger>(
            "reset_neutral",
            std::bind(&MetricsAnalysisNode::handleResetNeutral, this, std::placeholders::_1, std::placeholders::_2));
        resetMetricsSrv_ = this->create_service<std_srvs::srv::Trigger>(
            "reset_metrics",
            std::bind(&MetricsAnalysisNode::handleResetMetrics, this, std::placeholders::_1, std::placeholders::_2));
        stopRecordingMetricsSrv_ = this->create_service<std_srvs::srv::Trigger>(
            "stop_metrics",
            std::bind(&MetricsAnalysisNode::handleStopRecording, this, std::placeholders::_1, std::placeholders::_2));
        togglePaintingSrv_ = this->create_service<std_srvs::srv::Trigger>(
            "toggle_painting",
            std::bind(&MetricsAnalysisNode::handleTogglePainting, this, std::placeholders::_1, std::placeholders::_2));
        clearPaintingSrv_ = this->create_service<std_srvs::srv::Trigger>(
            "clear_painting",
            std::bind(&MetricsAnalysisNode::handleClearPainting, this, std::placeholders::_1, std::placeholders::_2));

        // Subscribers
        faesslerProfilingSubscriber_ = this->create_subscription<FaesslerProfilingMsg>(
            "/rpi_faessler/profiling", 10, std::bind(&MetricsAnalysisNode::faesslerProfilingMsgCallback, this, _1));
        ledPoseProfilingSubscriber_ = this->create_subscription<LedPoseProfilingMsg>(
            "/rpi_led/profiling", 10, std::bind(&MetricsAnalysisNode::ledPoseProfilingMsgCallback, this, _1));
        opticalPoseSubscriber_ = this->create_subscription<ControllerPoseMsg>(
            "rpi_led/pose", rclcpp::SensorDataQoS(), std::bind(&MetricsAnalysisNode::opticalPoseMsgCallback, this, _1));
        controllerPressedSubscriber_ = this->create_subscription<teleop_messages::msg ::ControllerPressed>(
            "/rpi_button/pressed", rclcpp::SensorDataQoS(),
            std::bind(&MetricsAnalysisNode::onControllerButtonMsg, this, _1));

        // --- Publishers ---
        // Faessler metrics
        maskProcessingPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/mask_processing_avg", 10);
        contoursMsPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/contours_ms_avg", 10);
        correspondenceVelPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/correspondence_vel_avg", 10);
        correspondenceBruteForcePub_ =
            this->create_publisher<std_msgs::msg::Float32>("metrics/correspondence_bruteforce_avg", 10);
        correspondenceRatioPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/correspondence_ratio", 10);
        solvePnPPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/solve_pnp_avg", 10);
        totalUpdatePub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/total_update_avg", 10);
        useRoiPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/use_roi_count", 10);
        useVelPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/use_vel_count", 10);
        useFaesslerCorrPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/use_faessler_corr_count", 10);
        pnpSuccessPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/pnp_success_count", 10);
        pnpFailPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/pnp_fail_count", 10);
        reprErrorAvgPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/reprojection_err_avg", 10);
        reprErrorStdDevPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/reprojection_err_std_dev", 10);
        contoursCountPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/contours_count_avg", 10);
        detectionsCountPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/detections_count_avg", 10);
        adaptiveThresholdPub_ = this->create_publisher<std_msgs::msg::Float64>("metrics/adaptive_threshold_avg", 10);
        // led node pub
        videoReadTimePub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/video_read_avg", 10);
        trackingTimePub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/video_tracking_avg", 10);
        publishTimePub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/led_publish_time_avg", 10);
        ledTotalTimePub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/led_total_time", 10);
        ledPoseFpsPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/led_pose_fps_avg", 10);
        poseSuccessPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/pose_msg_success", 10);
        poseFailPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/pose_msg_fail", 10);
        // poses
        opticalPosePub_ = this->create_publisher<PoseRPYMsg>("metrics/optical_pose_rpy", 10);
        tfPosePub_ = this->create_publisher<PoseRPYMsg>("metrics/tf_pose_rpy", 10);
        tool0Pub_ = this->create_publisher<PoseRPYMsg>("metrics/tf_tool0", 10);
        opticalPoseStatsPub_ = this->create_publisher<PoseStatsMsg>("metrics/optical_pose_stats", 10);
        tfPoseStatsPub_ = this->create_publisher<PoseStatsMsg>("metrics/tf_pose_stats", 10);
        // contour recovery
        recoverToMinDetPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/recover_to_min", 10);
        recoverToMaxDetPub_ = this->create_publisher<std_msgs::msg::UInt64>("metrics/recover_to_max", 10);
        // head compensation metrics
        headCompMetricsPub_ = this->create_publisher<CompensationMetricsMsg>("metrics/head_compensation", 10);
        // teleop button press latency
        teleopLatencyPub_ = this->create_publisher<std_msgs::msg::Float32>("metrics/teleop_latency_ms", 10);
        // simulated paint gun status
        paintGunOnPub_ = this->create_publisher<std_msgs::msg::Bool>("/gun_on", 10);

        // Marker Publisher for rviz visualization
        teleopMarkerPub_ = this->create_publisher<visualization_msgs::msg::Marker>("/marker/tool0_path", 10);
        rawMarkerPub_ = this->create_publisher<visualization_msgs::msg::Marker>("/marker/tool0_raw_path", 10);

        RCLCPP_INFO(this->get_logger(), "Metrics node initialized");
    }

  private:
    void timer33MsCallback()
    {
        // printImuHatTuning();
    }

    // used to TELEOP LÖATENCY experiment
    void timer10MsCallback()
    {
        // rebroadcastTool0();
    }

    void timer23MsCallback()
    {
        retransmitControllerTfPose();
        publishPaintGunStatus();

        if (isPainting_ && isControllerPressed_)
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *(this->get_clock()), 1000, "WATCH OUT GANG WE PAINTING!");
            rebroadcastTool0();
            rvizPaintTool0();
            rvizPaintTool0Uncompped();
        }

        // RCLCPP_INFO(this->get_logger(), "Painting %d isControllerPressed_: %d", isPainting_, isControllerPressed_);
    }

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
                                 "dX raw=%.3f comp=%.3f (%.1f%%) | "
                                 "dY raw=%.3f comp=%.3f (%.1f%%) | "
                                 "dZ raw=%.3f comp=%.3f (%.1f%%) | "
                                 "Roll raw=%.2f comp=%.2f (%.1f%%) deg | "
                                 "Norm raw=%.3f comp=%.3f (%.1f%%)",
                                 dRoll * 180.0 / M_PI,  // head roll
                                 dPitch * 180.0 / M_PI, // head pitch
                                 dYaw * 180.0 / M_PI,   // head yaw
                                 dxRaw, dxComp, impX, dyRaw, dyComp, impY, dzRaw, dzComp, impZ, dRollRaw * 180.0 / M_PI,
                                 dRollComp * 180.0 / M_PI, impRoll, normRaw, normComp, impNorm);

            // publish stats
            CompensationMetricsMsg metricsMsg;
            metricsMsg.dx_raw = dxRaw;
            metricsMsg.dx_comp = dxComp;
            metricsMsg.imp_x = impX;

            metricsMsg.dy_raw = dyRaw;
            metricsMsg.dy_comp = dyComp;
            metricsMsg.imp_y = impY;

            metricsMsg.dz_raw = dzRaw;
            metricsMsg.dz_comp = dzComp;
            metricsMsg.imp_z = impZ;

            metricsMsg.droll_raw_deg = dRollRaw * 180.0 / M_PI;
            metricsMsg.droll_comp_deg = dRollComp * 180.0 / M_PI;
            metricsMsg.imp_roll = impRoll;

            metricsMsg.norm_raw = normRaw;
            metricsMsg.norm_comp = normComp;
            metricsMsg.imp_norm = impNorm;

            // head deltas
            metricsMsg.head_roll_deg = dRoll * 180.0 / M_PI;
            metricsMsg.head_pitch_deg = dPitch * 180.0 / M_PI;
            metricsMsg.head_yaw_deg = dYaw * 180.0 / M_PI;

            headCompMetricsPub_->publish(metricsMsg);
        }
        else
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 1000,
                                 "Waiting for raw, comp controller, and head base frames...");
        }
    }

    inline float rad2deg(float rad) { return rad * 180.0f / static_cast<float>(M_PI); }

    void retransmitControllerTfPose()
    {
        geometry_msgs::msg::TransformStamped tfStamped;

        try
        {
            tfStamped = tfBuffer_->lookupTransform(worldFrame_, "controller_comp_frame",
                                                   tf2::TimePointZero); // get latest available transform

            PoseRPYMsg poseMsg;
            poseMsg.header = tfStamped.header;
            poseMsg.x = tfStamped.transform.translation.x;
            poseMsg.y = tfStamped.transform.translation.y;
            poseMsg.z = tfStamped.transform.translation.z;

            tf2::Quaternion q;
            tf2::fromMsg(tfStamped.transform.rotation, q);
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            poseMsg.roll = rad2deg(roll);
            poseMsg.pitch = rad2deg(pitch);
            poseMsg.yaw = rad2deg(yaw);

            tfPosePub_->publish(poseMsg);

            // publish avg and std dev
            if (isRecording_)
            {
                tfPoseHistory_.push_back(poseMsg);               // add to buffer
                if (tfPoseHistory_.size() > POSE_HISTORY_WINDOW) // use window
                {
                    tfPoseHistory_.erase(tfPoseHistory_.begin());
                }
            }

            PoseStats stats = computePoseStats(tfPoseHistory_);

            if (isRecording_)
            {
                tfStdDevTranslHistory_.push_back(stats.stdTranslation);
                tfStdDevRotationHistory_.push_back(stats.stdRotation);
            }

            publishPoseStats(tfPoseStatsPub_, tfStdDevTranslHistory_, tfStdDevRotationHistory_, stats);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Could not transform %s to %s: %s",
                                 worldFrame_.c_str(), "controller_comp_frame", ex.what());
        }
    };

    // ros2 service call /reset_neutral std_srvs/srv/Trigger {}
    void handleResetNeutral(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                            std::shared_ptr<std_srvs::srv::Trigger::Response>)
    {
        haveNeutral_ = false;
    }

    void handleResetMetrics(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {
        // Clear float vectors
        readTimeList_.clear();
        trackingTimeList_.clear();
        publishTimeList_.clear();
        ledTotalTimeList_.clear();
        effectiveFpsList_.clear();

        maskProcessingMsList_.clear();
        contoursMsList_.clear();
        correspondenceVelMsList_.clear();
        correspondenceBruteForceList_.clear();
        solvePnPMsList_.clear();
        totalUpdateMsList_.clear();
        reprojectionErrorList_.clear();
        adaptiveThresholdList_.clear();

        // Reset counters
        countUseRoi_ = 0;
        countUseVel_ = 0;
        countUseFaesslerCorr_ = 0;
        countPnPSuccess_ = 0;
        countPnPFail_ = 0;
        countPoseMsgSuccess_ = 0;
        countPoseMsgFail_ = 0;

        // Clear size_t vectors
        contoursCountList_.clear();
        detectionsCountList_.clear();

        // clear pose buffers
        opticalPoseHistory_.clear();
        tfPoseHistory_.clear();
        ledStdDevTranslHistory_.clear();
        ledStdDevRotationHistory_.clear();
        tfStdDevTranslHistory_.clear();
        tfStdDevRotationHistory_.clear();

        // pose recovery
        // recoverToMinDetCount_ = 0;
        // recoverToMaxDetCount_ = 0;
        // inOcclusionMin_ = false;
        // inOcclusionMax_ = false;
        // waitingForRecoveryMin_ = false;
        // waitingForRecoveryMax_ = false;

        // start recording again
        isRecording_ = true;

        resp->success = true;
        resp->message = "Metrics buffers reset!";
    }

    void handleStopRecording(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {
        isRecording_ = false;

        resp->success = true;
        resp->message = "Recording stopped";
    }

    void handleTogglePainting(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                              std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {
        isPainting_ = !isPainting_;

        resp->success = true;

        if (isPainting_)
        {
            resp->message = "Painting GO!";
        }
        else
        {
            resp->message = "Painting STOP!";
        }
    }

    void handleClearPainting(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {
        visualization_msgs::msg::Marker delete_msg;
        delete_msg.header.frame_id = worldFrame_;
        delete_msg.action = visualization_msgs::msg::Marker::DELETEALL;
        teleopMarkerPub_->publish(delete_msg);
        rawMarkerPub_->publish(delete_msg);
        rvizMarkerTrajectory_.clear();
        rvizRawMarkerTrajectory_.clear();

        resp->success = true;
        resp->message = "Clear painting markers";
    }

    void opticalPoseMsgCallback(const ControllerPoseMsg::SharedPtr msg)
    {
        tf2::Quaternion q;
        tf2::fromMsg(msg->pose.orientation, q);

        double roll, pitch, yaw;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

        PoseRPYMsg rpyMsg;
        rpyMsg.x = msg->pose.position.x;
        rpyMsg.y = msg->pose.position.y;
        rpyMsg.z = msg->pose.position.z;
        rpyMsg.roll = rad2deg(roll);
        rpyMsg.pitch = rad2deg(pitch);
        rpyMsg.yaw = rad2deg(yaw);

        opticalPosePub_->publish(rpyMsg);

        // publish avg and std dev
        if (isRecording_)
        {
            opticalPoseHistory_.push_back(rpyMsg);                // add to buffer
            if (opticalPoseHistory_.size() > POSE_HISTORY_WINDOW) // use window
            {
                opticalPoseHistory_.erase(opticalPoseHistory_.begin());
            }
        }
        PoseStats stats = computePoseStats(opticalPoseHistory_);

        if (isRecording_)
        {
            ledStdDevTranslHistory_.push_back(stats.stdTranslation);
            ledStdDevRotationHistory_.push_back(stats.stdRotation);
        }

        publishPoseStats(opticalPoseStatsPub_, ledStdDevTranslHistory_, ledStdDevRotationHistory_, stats);

        // pose success count
        if (isRecording_)
        {
            bool poseSuccess = msg->success;
            if (poseSuccess)
            {
                ++countPoseMsgSuccess_;
            }
            else
            {
                ++countPoseMsgFail_;
            }
        }

        // publish
        publishCount(poseSuccessPub_, countPoseMsgSuccess_);
        publishCount(poseFailPub_, countPoseMsgFail_);
    }

    void ledPoseProfilingMsgCallback(const LedPoseProfilingMsg::SharedPtr msg)
    {
        float readTimeMs = msg->read_time_ms;
        float trackingTimeMs = msg->tracking_time_ms;
        float publishTimeMs = msg->publish_time_ms;
        float totalTimeMs = msg->total_time_ms;
        float fps = msg->effective_fps;

        // push to lists if valid
        if (isRecording_)
        {
            if (readTimeMs > 0.0f)
                readTimeList_.push_back(readTimeMs);

            if (trackingTimeMs > 0.0f)
                trackingTimeList_.push_back(trackingTimeMs);

            if (publishTimeMs > 0.0f)
                publishTimeList_.push_back(publishTimeMs);

            if (totalTimeMs > 0.0f)
                ledTotalTimeList_.push_back(totalTimeMs);

            if (fps > 0.0f)
                effectiveFpsList_.push_back(fps);
        }

        publishLedPoseProfiling();
    }

    void publishLedPoseProfiling()
    {
        publishAvg<std_msgs::msg::Float32>(ledPoseFpsPub_, effectiveFpsList_);
        publishAvg<std_msgs::msg::Float32>(videoReadTimePub_, readTimeList_);
        publishAvg<std_msgs::msg::Float32>(trackingTimePub_, trackingTimeList_);
        publishAvg<std_msgs::msg::Float32>(publishTimePub_, publishTimeList_);
        publishAvg<std_msgs::msg::Float32>(ledTotalTimePub_, ledTotalTimeList_);

        RCLCPP_INFO_ONCE(this->get_logger(), "Publishing LED Pose metrics...");
    }

    void faesslerProfilingMsgCallback(const FaesslerProfilingMsg::SharedPtr msg)
    {
        // get data from msg
        float maskProcessingMs = msg->mask_processing_ms;
        float contoursMs = msg->contours_ms;
        float correspondecesLkMs = msg->correspondences_vel_ms;
        float bruteForceCorrespondenceMs = msg->brute_force_correspondence_ms;
        float solvePnpMs = msg->solve_pnp_ms;
        float totalUpdateMs = msg->total_update_ms;
        bool useRoi = msg->use_roi;
        bool useVel = msg->use_vel;
        bool useFaesslerCorr = msg->use_faessler_corr;
        float reprojError = msg->reprojection_error;
        bool pnpSuccess = msg->pnp_success;
        size_t contourCount = msg->contours_this_update;
        size_t detectionCount = msg->detections_this_update;
        double adaptiveThreshold = msg->adaptive_threshold_value;

        // push to lists if valid
        if (isRecording_)
        {
            if (maskProcessingMs > 0.0f)
                maskProcessingMsList_.push_back(maskProcessingMs);

            if (contoursMs > 0.0f)
                contoursMsList_.push_back(contoursMs);

            if (correspondecesLkMs > 0.0f)
                correspondenceVelMsList_.push_back(correspondecesLkMs);

            if (bruteForceCorrespondenceMs > 0.0f)
                correspondenceBruteForceList_.push_back(bruteForceCorrespondenceMs);

            if (solvePnpMs > 0.0f)
                solvePnPMsList_.push_back(solvePnpMs);

            if (totalUpdateMs > 0.0f)
                totalUpdateMsList_.push_back(totalUpdateMs);

            if (reprojError < std::numeric_limits<float>::infinity())
                reprojectionErrorList_.push_back(reprojError);

            // always add to the list even if zero
            contoursCountList_.push_back(contourCount);
            detectionsCountList_.push_back(detectionCount);

            if (adaptiveThreshold > 0.0)
                adaptiveThresholdList_.push_back(adaptiveThreshold);

            // count booleans
            if (useRoi)
                ++countUseRoi_;

            if (useVel)
                ++countUseVel_;

            if (useFaesslerCorr)
                ++countUseFaesslerCorr_;

            if (pnpSuccess)
                ++countPnPSuccess_;
            else
                ++countPnPFail_;
        }
        // ------ detection recovery ------
        measureContourRecovery(detectionCount, pnpSuccess);

        publishFaesslerProfiling();
    }

    void measureContourRecovery(const size_t &detectionCount, const bool &pnpSuccess)
    {
        // === General reappearance trigger ===
        if (detectionCount == 0)
        {
            // Full occlusion
            if (!inOcclusionMin_ || !inOcclusionMax_)
            {
                inOcclusionMin_ = true;
                inOcclusionMax_ = true;
                waitingForRecoveryMin_ = false;
                waitingForRecoveryMax_ = false;

                recoverToMinDetCount_ = 0;
                recoverToMaxDetCount_ = 0;
            }
        }
        else if (detectionCount > 0)
        {
            // First nonzero detection → start counters
            if (inOcclusionMin_ && !waitingForRecoveryMin_)
            {
                waitingForRecoveryMin_ = true;
            }

            if (inOcclusionMax_ && !waitingForRecoveryMax_)
            {
                waitingForRecoveryMax_ = true;
            }
        }

        // === MIN LED RECOVERY (≥4 LEDs) ===
        if (waitingForRecoveryMin_)
        {
            ++recoverToMinDetCount_;
            if (detectionCount >= MIN_LED_DETECTIONS && pnpSuccess)
            {
                inOcclusionMin_ = false;
                waitingForRecoveryMin_ = false;
            }
        }

        // === MAX LED RECOVERY (==5 LEDs) ===
        if (waitingForRecoveryMax_)
        {
            ++recoverToMaxDetCount_;
            if (detectionCount == MAX_LED_DETECTIONS && pnpSuccess)
            {
                inOcclusionMax_ = false;
                waitingForRecoveryMax_ = false;
            }
        }
    }

    void publishFaesslerProfiling()
    {
        publishAvg<std_msgs::msg::Float32>(maskProcessingPub_, maskProcessingMsList_);
        publishAvg<std_msgs::msg::Float32>(contoursMsPub_, contoursMsList_);
        publishAvg<std_msgs::msg::Float32>(correspondenceVelPub_, correspondenceVelMsList_);
        publishAvg<std_msgs::msg::Float32>(correspondenceBruteForcePub_, correspondenceBruteForceList_);
        publishAvg<std_msgs::msg::Float32>(solvePnPPub_, solvePnPMsList_);
        publishAvg<std_msgs::msg::Float32>(totalUpdatePub_, totalUpdateMsList_);
        publishAvgAndStd<std_msgs::msg::Float32>(reprErrorAvgPub_, reprErrorStdDevPub_, reprojectionErrorList_);
        publishAvg<std_msgs::msg::Float32>(contoursCountPub_, contoursCountList_);
        publishAvg<std_msgs::msg::Float32>(detectionsCountPub_, detectionsCountList_);
        publishAvg<std_msgs::msg::Float64>(adaptiveThresholdPub_, adaptiveThresholdList_);

        publishCount(useRoiPub_, countUseRoi_);
        publishCount(useVelPub_, countUseVel_);
        publishCount(useFaesslerCorrPub_, countUseFaesslerCorr_);
        publishCount(pnpSuccessPub_, countPnPSuccess_);
        publishCount(pnpFailPub_, countPnPFail_);

        // publish ratios
        std_msgs::msg::Float32 msg;
        float vel_vs_bruteforce = static_cast<float>(countUseVel_) /
                                  (static_cast<float>(countUseVel_) + static_cast<float>(countUseFaesslerCorr_));
        msg.data = vel_vs_bruteforce;
        correspondenceRatioPub_->publish(msg);

        // Contoure recovery
        publishCount(recoverToMinDetPub_, recoverToMinDetCount_);
        publishCount(recoverToMaxDetPub_, recoverToMaxDetCount_);

        RCLCPP_INFO_ONCE(this->get_logger(), "Publishing Faessler metrics...");
    }

    // ---- helpers ----
    template <typename MsgT, typename PublisherT, typename T>
    void publishAvg(PublisherT &pub, const std::vector<T> &data)
    {
        if (data.empty())
            return;

        double sum = std::accumulate(data.begin(), data.end(), 0.0,
                                     [](double acc, T val) { return acc + static_cast<double>(val); });

        double avg = sum / static_cast<double>(data.size());

        MsgT msg{};
        if constexpr (std::is_same_v<MsgT, std_msgs::msg::Float32>)
        {
            msg.data = static_cast<float>(avg);
        }
        else if constexpr (std::is_same_v<MsgT, std_msgs::msg::Float64>)
        {
            msg.data = static_cast<double>(avg);
        }
        else if constexpr (std::is_same_v<MsgT, std_msgs::msg::UInt64>)
        {
            msg.data = static_cast<uint64_t>(avg);
        }
        else
        {
            static_assert(!std::is_same_v<MsgT, MsgT>, "Unsupported message type");
        }

        pub->publish(msg);
    }

    template <typename MsgT, typename PublisherMeanT, typename PublisherStdT, typename T>
    void publishAvgAndStd(PublisherMeanT &pubMean, PublisherStdT &pubStd, const std::vector<T> &data)
    {
        if (data.empty())
            return;

        // Mean
        double sum = std::accumulate(data.begin(), data.end(), 0.0,
                                     [](double acc, T val) { return acc + static_cast<double>(val); });
        double mean = sum / static_cast<double>(data.size());

        // Stddev (population)
        double accum = 0.0;
        for (auto val : data)
        {
            double diff = static_cast<double>(val) - mean;
            accum += diff * diff;
        }
        double variance = accum / static_cast<double>(data.size());
        double stddev = std::sqrt(variance);

        // Mean msg
        MsgT meanMsg{};
        if constexpr (std::is_same_v<MsgT, std_msgs::msg::Float32>)
        {
            meanMsg.data = static_cast<float>(mean);
        }
        else if constexpr (std::is_same_v<MsgT, std_msgs::msg::UInt64>)
        {
            meanMsg.data = static_cast<uint64_t>(mean);
        }
        else
        {
            static_assert(!std::is_same_v<MsgT, MsgT>, "Unsupported message type for mean");
        }
        pubMean->publish(meanMsg);

        // Stddev msg
        MsgT stdMsg{};
        if constexpr (std::is_same_v<MsgT, std_msgs::msg::Float32>)
        {
            stdMsg.data = static_cast<float>(stddev);
        }
        else if constexpr (std::is_same_v<MsgT, std_msgs::msg::UInt64>)
        {
            stdMsg.data = static_cast<uint64_t>(stddev);
        }
        else
        {
            static_assert(!std::is_same_v<MsgT, MsgT>, "Unsupported message type for stddev");
        }
        pubStd->publish(stdMsg);
    }

    PoseStats computePoseStats(const std::vector<PoseRPYMsg> &data)
    {
        PoseStats stats{};
        if (data.empty())
            return stats;

        auto compute = [&](auto getter)
        {
            double sum = 0.0;
            for (const auto &p : data)
                sum += getter(p);
            double mean = sum / data.size();

            double accum = 0.0;
            for (const auto &p : data)
            {
                double diff = getter(p) - mean;
                accum += diff * diff;
            }
            double stddev = std::sqrt(accum / data.size());
            return std::pair<float, float>{static_cast<float>(mean), static_cast<float>(stddev)};
        };

        // per-axis
        std::tie(stats.meanX, stats.stdX) = compute([](auto &p) { return p.x; });
        std::tie(stats.meanY, stats.stdY) = compute([](auto &p) { return p.y; });
        std::tie(stats.meanZ, stats.stdZ) = compute([](auto &p) { return p.z; });
        std::tie(stats.meanRoll, stats.stdRoll) = compute([](auto &p) { return p.roll; });
        std::tie(stats.meanPitch, stats.stdPitch) = compute([](auto &p) { return p.pitch; });
        std::tie(stats.meanYaw, stats.stdYaw) = compute([](auto &p) { return p.yaw; });

        // aggregate stddevs
        stats.stdTranslation =
            std::sqrt((stats.stdX * stats.stdX + stats.stdY * stats.stdY + stats.stdZ * stats.stdZ) / 3.0);

        stats.stdRotation = std::sqrt(
            (stats.stdRoll * stats.stdRoll + stats.stdPitch * stats.stdPitch + stats.stdYaw * stats.stdYaw) / 3.0);

        return stats;
    }

    void publishPoseStats(rclcpp::Publisher<PoseStatsMsg>::SharedPtr pub, const std ::vector<float> &stdTransHistory,
                          const std::vector<float> &stdRotationHistory, const PoseStats &stats)
    {
        // --- Compute running averages ---
        auto avg = [](const std::vector<float> &vec) -> double
        {
            if (vec.empty())
                return 0.0;
            double sum = std::accumulate(vec.begin(), vec.end(), 0.0);
            return sum / static_cast<double>(vec.size());
        };

        double avgStdTransl = avg(stdTransHistory);
        double avgStdRot = avg(stdRotationHistory);

        // Mean pose message
        PoseRPYMsg meanMsg;
        meanMsg.x = stats.meanX;
        meanMsg.y = stats.meanY;
        meanMsg.z = stats.meanZ;
        meanMsg.roll = stats.meanRoll;
        meanMsg.pitch = stats.meanPitch;
        meanMsg.yaw = stats.meanYaw;

        // Stddev pose message
        PoseRPYMsg stdMsg;
        stdMsg.x = stats.stdX;
        stdMsg.y = stats.stdY;
        stdMsg.z = stats.stdZ;
        stdMsg.roll = stats.stdRoll;
        stdMsg.pitch = stats.stdPitch;
        stdMsg.yaw = stats.stdYaw;

        PoseStatsMsg poseStatsMsg;
        poseStatsMsg.header.stamp = this->now();
        poseStatsMsg.mean = meanMsg;
        poseStatsMsg.std_dev = stdMsg;
        poseStatsMsg.std_dev_transl = avgStdTransl;
        poseStatsMsg.std_dev_rot = avgStdRot;

        pub->publish(poseStatsMsg);
    }

    template <typename PublisherT> void publishCount(PublisherT &pub, size_t count)
    {
        std_msgs::msg::UInt64 msg;
        msg.data = static_cast<uint64_t>(count);
        pub->publish(msg);
    }

    void rebroadcastTool0()
    {
        geometry_msgs::msg::TransformStamped tfStamped;

        try
        {
            // Get latest transform of tool0 w.r.t. world
            tfStamped = tfBuffer_->lookupTransform(worldFrame_, "tool0", tf2::TimePointZero);

            PoseRPYMsg poseMsg;
            poseMsg.header = tfStamped.header;
            poseMsg.x = tfStamped.transform.translation.x;
            poseMsg.y = tfStamped.transform.translation.y;
            poseMsg.z = tfStamped.transform.translation.z;

            // Convert quaternion to RPY
            tf2::Quaternion q;
            tf2::fromMsg(tfStamped.transform.rotation, q);
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

            poseMsg.roll = rad2deg(roll);
            poseMsg.pitch = rad2deg(pitch);
            poseMsg.yaw = rad2deg(yaw);

            tool0Pub_->publish(poseMsg);

            // -------------------------- BUTTON PRESS TO TELEOP LATENCY START --------------------------
            if (latencyStartCaptured_ && !tool0HasMoved_)
            {
                // Compare current tool0 pose to previous one
                double dx = tfStamped.transform.translation.x - lastTool0Transform_.translation.x;
                double dy = tfStamped.transform.translation.y - lastTool0Transform_.translation.y;
                double dz = tfStamped.transform.translation.z - lastTool0Transform_.translation.z;
                double movementNorm = std::sqrt(dx * dx + dy * dy + dz * dz);

                if (movementNorm > 0.002)
                { // threshold for any detectable movement
                    firstTool0MoveTimestamp_ = this->now();
                    tool0HasMoved_ = true;
                    double latency_ms = (firstTool0MoveTimestamp_ - pressTimestamp_).seconds() * 1000.0;
                    RCLCPP_INFO(this->get_logger(), "First tool0 movement detected at %.6f (latency = %.4f ms)",
                                firstTool0MoveTimestamp_.seconds(), latency_ms);

                    std_msgs::msg::Float32 latencyMsg;
                    latencyMsg.data = static_cast<float>(latency_ms);
                    teleopLatencyPub_->publish(latencyMsg);

                    latencyStartCaptured_ = false;
                }
                else
                {
                    // RCLCPP_INFO(this->get_logger(), "Not enough movement for button teleop measurement!; %f",
                    //             movementNorm);
                }
            }

            lastTool0Transform_ = tfStamped.transform;
            // -------------------------- BUTTON PRESS TO TELEOP LATENCY END --------------------------
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Could not transform %s to %s: %s",
                                 worldFrame_.c_str(), "tool0", ex.what());
        }
    }

    void rvizPaintTool0()
    {
        geometry_msgs::msg::TransformStamped tfStamped;

        try
        {
            // Get latest transform of tool0 w.r.t. world
            tfStamped = tfBuffer_->lookupTransform(worldFrame_, "tool0", tf2::TimePointZero);

            visualization_msgs::msg::Marker lineStrip;
            lineStrip.header.frame_id = worldFrame_; // same frame as tf
            lineStrip.header.stamp = this->get_clock()->now();
            lineStrip.ns = "tool0_trace";
            lineStrip.id = 0;
            lineStrip.type = visualization_msgs::msg::Marker::LINE_STRIP;
            lineStrip.action = visualization_msgs::msg::Marker::ADD;

            // Line thickness
            lineStrip.scale.x = 0.01;

            // Color (red, fully opaque)
            lineStrip.color.r = 1.0;
            lineStrip.color.g = 0.0;
            lineStrip.color.b = 0.0;
            lineStrip.color.a = 1.0;

            // Append the current tool0 position
            geometry_msgs::msg::Point p;
            p.x = tfStamped.transform.translation.x;
            p.y = tfStamped.transform.translation.y;
            p.z = tfStamped.transform.translation.z;
            lineStrip.points.push_back(p);

            rvizMarkerTrajectory_.push_back(p);
            lineStrip.points = rvizMarkerTrajectory_;

            // Publish
            teleopMarkerPub_->publish(lineStrip);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Could not transform %s to %s: %s",
                                 worldFrame_.c_str(), "tool0", ex.what());
        }
    }

    void rvizPaintTool0Uncompped()
    {
        geometry_msgs::msg::TransformStamped rawTf, tool0Tf;
        std::string targetFrameName = "controller_tool_aligned_uncompped";

        try
        {
            // Lookup uncompensated and compensated transforms in world frame
            rawTf = tfBuffer_->lookupTransform(worldFrame_, targetFrameName, tf2::TimePointZero);
            tool0Tf = tfBuffer_->lookupTransform(worldFrame_, "tool0", tf2::TimePointZero);

            // Convert to tf2 transforms for math
            tf2::Transform raw, comp;
            tf2::fromMsg(rawTf.transform, raw);
            tf2::fromMsg(tool0Tf.transform, comp);

            // Compute translation offset between raw and compensated
            tf2::Vector3 offset = raw.getOrigin() - comp.getOrigin();

            // Subtract offset to align raw trajectory visually with tool0
            tf2::Vector3 corrected = raw.getOrigin() - offset;

            // Fill the visualization marker
            visualization_msgs::msg::Marker lineStrip;
            lineStrip.header.frame_id = worldFrame_;
            lineStrip.header.stamp = this->get_clock()->now();
            lineStrip.ns = "tool0_uncomp_trace";
            lineStrip.id = 1;
            lineStrip.type = visualization_msgs::msg::Marker::LINE_STRIP;
            lineStrip.action = visualization_msgs::msg::Marker::ADD;

            // Line thickness
            lineStrip.scale.x = 0.01;

            // Color (bright yellow)
            lineStrip.color.r = 1.0;
            lineStrip.color.g = 1.0;
            lineStrip.color.b = 0.0;
            lineStrip.color.a = 1.0;

            // Append corrected point
            geometry_msgs::msg::Point p;
            p.x = corrected.x();
            p.y = corrected.y();
            p.z = corrected.z();
            lineStrip.points.push_back(p);

            rvizRawMarkerTrajectory_.push_back(p);
            lineStrip.points = rvizRawMarkerTrajectory_;

            // Publish
            rawMarkerPub_->publish(lineStrip);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Could not transform %s to %s: %s",
                                 worldFrame_.c_str(), targetFrameName.c_str(), ex.what());
        }
    }

    void onControllerButtonMsg(const ControllerPressedMsg::SharedPtr msg)
    {
        isControllerPressed_ = msg->is_pressed;

        if (isControllerPressed_)
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *(this->get_clock()), 2000, "Teleop ON!");
        }

        // -------------------------- BUTTON PRESS TO TELEOP LATENCY --------------------------
        if (isControllerPressed_ && !buttonPreviouslyPressed_)
        {
            // rising edge detected
            pressTimestamp_ = msg->header.stamp;
            latencyStartCaptured_ = true;
            tool0HasMoved_ = false;
            RCLCPP_INFO(this->get_logger(), "Button pressed at %.6f", pressTimestamp_.seconds());
        }
        buttonPreviouslyPressed_ = isControllerPressed_;
    }

    void publishPaintGunStatus()
    {
        std_msgs::msg::Bool paintGunMsg;
        paintGunMsg.data = isPainting_;
        paintGunOnPub_->publish(paintGunMsg);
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
