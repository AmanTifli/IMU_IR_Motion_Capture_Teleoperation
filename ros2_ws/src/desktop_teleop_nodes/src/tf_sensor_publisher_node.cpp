#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "teleop_messages/msg/controller_pose.hpp"
#include "teleop_messages/msg/controller_pressed.hpp"
#include <Eigen/Geometry>
#include <Eigen/src/Core/util/IndexedViewHelper.h>
#include <Eigen/src/Geometry/Quaternion.h>
#include <cmath>
#include <memory>
#include <message_filters/subscriber.hpp>
#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>
#include <optional>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace // constants
{
static const std::string NODE_NAME = "tf_sensor_publisher";
}; // namespace

namespace teleop_tracking
{
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::TransformStamped;
using std::placeholders::_1;
using std::placeholders::_2;
using ControllerPoseMsg = teleop_messages::msg::ControllerPose;
using PoseMsg = geometry_msgs::msg::Pose;
using ImuMsg = sensor_msgs::msg::Imu;
using ControllerPressedMsg = teleop_messages::msg::ControllerPressed;
using QuaternionMsg = geometry_msgs::msg::Quaternion;

class TfSensorPublisherNode : public rclcpp::Node
{
  private:
    // subscribers
    rclcpp::Subscription<ControllerPoseMsg>::SharedPtr controllerPoseSubscriber_;
    rclcpp::Subscription<ImuMsg>::SharedPtr headImuMessageSubscriber_;
    rclcpp::Subscription<ControllerPressedMsg>::SharedPtr controllerPressedSubscriber_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr controllerImuMessageSubscriber_;

    // try synchronized message filter
    message_filters::Subscriber<ControllerPoseMsg> controllerPoseSub_;
    message_filters::Subscriber<ImuMsg> headImuSub_;
    typedef message_filters::sync_policies::ApproximateTime<ControllerPoseMsg, ImuMsg> SyncPolicy;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    // subscribed topics
    std::string rpiPoseTopic_;
    std::string rpiHatImuTopic_;
    std::string rpiControllerImuTopic_;
    std::string rpiControllerPressedTopic_;

    // TF
    std::shared_ptr<tf2_ros::TransformBroadcaster> tfBroadcaster_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tfStaticBroadcaster_;

    // frame names
    std::string tfWorldFrameName_;
    std::string tfHeadImuFrameName_;
    std::string tfCameraFrameName_;
    std::string tfCameraOpticalFrameName_;
    std::string tfControllerFrameName_;
    std::string tfControllerImuFrameName_;

    // composed transform
    tf2_ros::Buffer tfBuffer_{this->get_clock()};
    tf2_ros::TransformListener tfListener_{tfBuffer_};
    geometry_msgs::msg::TransformStamped head0_; // neutral head (world->head_base)
    bool haveHead0_{false};

    // extrinsics
    double camImuTx_, camImuTy_, camImuTz_, camImuRollDeg_, camImuPitchDeg_, camImuYawDeg_;
    double imuTrimRoll_, imuTrimPitch_, imuTrimYaw_;
    OnSetParametersCallbackHandle::SharedPtr callbackHandle_;

    // EMA filter
    PoseStamped::SharedPtr lastSmoothedPose_ = nullptr;
    double emaAlpha_;
    double cameraFps_;
    double controllerOrientationBeta_;

    // controller button logic
    bool lastButtonState_ = false;

    // controller rotation fusion
    std::optional<tf2::Quaternion> imuControllerOrientation_ = std::nullopt;

  public:
    TfSensorPublisherNode() : rclcpp::Node(NODE_NAME)
    {
        // subscribed topics
        rpiPoseTopic_ = this->declare_parameter<std::string>("controller_pose_topic", "/rpi_led/pose");
        rpiHatImuTopic_ = this->declare_parameter<std::string>("hat_imu_topic", "/rpi_imu/hat");
        rpiControllerImuTopic_ = this->declare_parameter<std::string>("controller_imu_topic", "/rpi_imu/controller");
        rpiControllerPressedTopic_ =
            this->declare_parameter<std::string>("controller_pressed_topic", "/rpi_button/pressed");

        // Frames
        tfWorldFrameName_ = this->declare_parameter<std::string>("world_frame", "operator_world");
        tfHeadImuFrameName_ = this->declare_parameter<std::string>("head_frame", "head_base");
        tfCameraFrameName_ = this->declare_parameter<std::string>("camera_frame", "camera_frame");
        tfCameraOpticalFrameName_ =
            this->declare_parameter<std::string>("camera_optical_frame", "camera_optical_frame");
        tfControllerFrameName_ = this->declare_parameter<std::string>("controller_frame", "controller_frame");
        tfControllerImuFrameName_ =
            this->declare_parameter<std::string>("controller_imu_frame", "controller_imu_frame");

        RCLCPP_INFO(this->get_logger(),
                    "Frames:\n  world_frame=%s\n  head_frame=%s\n  camera_frame=%s\n  camera_optical_frame=%s\n  "
                    "controller_frame=%s\n"
                    "controller_imu_frame=%s",
                    tfWorldFrameName_.c_str(), tfHeadImuFrameName_.c_str(), tfCameraFrameName_.c_str(),
                    tfCameraOpticalFrameName_.c_str(), tfControllerFrameName_.c_str(),
                    tfControllerImuFrameName_.c_str());

        // IMU->camera extrinsics
        camImuTx_ = this->declare_parameter<double>("imu_to_camera.tx", 0.16);
        camImuTy_ = this->declare_parameter<double>("imu_to_camera.ty", -0.095);
        camImuTz_ = this->declare_parameter<double>("imu_to_camera.tz", 0.025);
        camImuRollDeg_ = this->declare_parameter<double>("imu_to_camera.roll_deg", 25.0);
        camImuPitchDeg_ = this->declare_parameter<double>("imu_to_camera.pitch_deg", 48.0);
        camImuYawDeg_ = this->declare_parameter<double>("imu_to_camera.yaw_deg", 68.0);

        // imu mount angle trim
        imuTrimRoll_ = this->declare_parameter<double>("imu_trim.roll_deg", 0.0);
        imuTrimPitch_ = this->declare_parameter<double>("imu_trim.pitch_deg", 0.0);
        imuTrimYaw_ = this->declare_parameter<double>("imu_trim.yaw_deg", 0.0);

        // EMA filter and velocity predictions
        emaAlpha_ = this->declare_parameter<double>("ema_alpha", 0.2);
        cameraFps_ = this->declare_parameter<double>("cam_fps", 43.0);

        // controller orientation fusion
        controllerOrientationBeta_ = this->declare_parameter<double>("orientation_fusion_beta", 0.6);

        RCLCPP_INFO(this->get_logger(),
                    "IMU->Camera extrinsics:\n"
                    "  tx=%.3f, ty=%.3f, tz=%.3f\n"
                    "  roll=%.2f deg, pitch=%.2f deg, yaw=%.2f deg",
                    camImuTx_, camImuTy_, camImuTz_, camImuRollDeg_, camImuPitchDeg_, camImuYawDeg_);

        // initialize subscribers
        // controllerPoseSubscriber_ = create_subscription<ControllerPoseMsg>(
        //     rpiPoseTopic_, rclcpp::SensorDataQoS(),
        //     std::bind(&TfSensorPublisherNode::controllerPoseMsgCallback, this, _1));
        // headImuMessageSubscriber_ = create_subscription<sensor_msgs::msg::Imu>(
        //     rpiHatImuTopic_, rclcpp::SensorDataQoS(), std::bind(&TfSensorPublisherNode::imuHatMSgCallback, this,
        //     _1));
        controllerImuMessageSubscriber_ = create_subscription<sensor_msgs::msg::Imu>(
            rpiControllerImuTopic_, rclcpp::SensorDataQoS(),
            std::bind(&TfSensorPublisherNode::imuControllerMSgCallback, this, _1));
        controllerPressedSubscriber_ = create_subscription<ControllerPressedMsg>(
            rpiControllerPressedTopic_, rclcpp::SensorDataQoS(),
            std::bind(&TfSensorPublisherNode::controllerPressedCallback, this, _1));

        // synced subscribers
        controllerPoseSub_.subscribe(this, "/rpi_led/pose", rmw_qos_profile_sensor_data);
        headImuSub_.subscribe(this, "/rpi_imu/hat", rmw_qos_profile_sensor_data);
        sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), controllerPoseSub_,
                                                                            headImuSub_);
        sync_->registerCallback(std::bind(&TfSensorPublisherNode::syncedCallback, this, _1, _2));

        // tf initialization
        tfStaticBroadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
        tfBroadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        tfBuffer_.setUsingDedicatedThread(true); // TF listens on its own thread

        // send static frames
        publishStaticImuCamera();
        publishStaticCameraToOptical();

        // callback for changing imu -> camera extrinsics
        callbackHandle_ =
            this->add_on_set_parameters_callback(std::bind(&TfSensorPublisherNode::setParametersCallback, this, _1));
    }

  private:
    void syncedCallback(const ControllerPoseMsg::ConstSharedPtr &poseMsg, const ImuMsg::ConstSharedPtr &imuMsg)
    {
        // Now pose and head IMU aligned in time.
        rclcpp::Time timeStamp = poseMsg->header.stamp;

        // Publish TF for head_base from imuMsg right here
        publishHeadTFFromImu(imuMsg, timeStamp);

        // Then do controller pose logic with consistent Tw_h
        processControllerPose(poseMsg, timeStamp);
    }

    void publishHeadTFFromImu(const sensor_msgs::msg::Imu::ConstSharedPtr &msg, const rclcpp::Time &timeStamp)
    {

        RCLCPP_INFO(this->get_logger(), "In HeadTFFRomImu");
        const double d2r = M_PI / 180.0;

        // Convert IMU quaternion
        tf2::Quaternion qSensor;
        tf2::fromMsg(msg->orientation, qSensor);
        qSensor.normalize();

        // Convert to Eigen for axis remap
        Eigen::Quaterniond qEig(qSensor.w(), qSensor.x(), qSensor.y(), qSensor.z());
        Eigen::Matrix3d R_A = qEig.toRotationMatrix();

        // Axis permutation (your original Y/Z swap)
        Eigen::Matrix3d M;
        M << 1, 0, 0, 0, 0, 1, 0, 1, 0;

        Eigen::Matrix3d R_B = M * R_A * M.transpose();
        Eigen::Quaterniond qEigB(R_B);

        tf2::Quaternion qRemap(qEigB.x(), qEigB.y(), qEigB.z(), qEigB.w());
        qRemap.normalize();

        // Trim offsets
        tf2::Quaternion qTrim;
        qTrim.setRPY(imuTrimRoll_ * d2r, imuTrimPitch_ * d2r, imuTrimYaw_ * d2r);
        qTrim.normalize();

        tf2::Quaternion qHead = qRemap * qTrim;
        qHead.normalize();

        // Publish world->head_base
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = timeStamp;
        t.header.frame_id = tfWorldFrameName_;
        t.child_frame_id = tfHeadImuFrameName_;
        t.transform.translation.x = 0.0;
        t.transform.translation.y = 0.0;
        t.transform.translation.z = 0.0;
        t.transform.rotation = tf2::toMsg(qHead);

        tfBroadcaster_->sendTransform(t);
    }

    void processControllerPose(const ControllerPoseMsg::ConstSharedPtr &msg, const rclcpp::Time &timeStamp)
    {
        RCLCPP_INFO(this->get_logger(), "In Process Controller Pose");

        PoseStamped teleopPose = filterAndPredictControllerPose(msg);

        // camera_optical -> controller
        TransformStamped t;
        t.header.stamp = timeStamp;
        t.header.frame_id = tfCameraOpticalFrameName_;
        t.child_frame_id = tfControllerFrameName_;
        t.transform.translation.x = teleopPose.pose.position.x;
        t.transform.translation.y = teleopPose.pose.position.y;
        t.transform.translation.z = teleopPose.pose.position.z;
        t.transform.rotation = teleopPose.pose.orientation;
        tfBroadcaster_->sendTransform(t);

        // Compensation code (Tw_h lookup, Delta computation, etc.)
        // stays exactly the same as in your current controllerPoseMsgCallback(),
        // except now Tw_h is guaranteed to exist at `timeStamp` because
        // publishHeadTFFromImu() just inserted it.

        t.transform.translation.x = teleopPose.pose.position.x;
        t.transform.translation.y = teleopPose.pose.position.y;
        t.transform.translation.z = teleopPose.pose.position.z;
        t.transform.rotation = teleopPose.pose.orientation;
        tfBroadcaster_->sendTransform(t);

        RCLCPP_INFO_ONCE(this->get_logger(), "Published frame %s with child %s", tfCameraOpticalFrameName_.c_str(),
                         tfControllerFrameName_.c_str());

        // set the head neutral for rotation compenstation
        if (!haveHead0_)
        {
            setHeadNeutral(timeStamp);
        }

        bool canTf = tfBuffer_.canTransform(tfHeadImuFrameName_, tfCameraOpticalFrameName_, timeStamp,
                                            rclcpp::Duration::from_seconds(0.05));
        if (haveHead0_ && canTf)
        {
            // head_base -> camera_optical
            auto Th_co = tfBuffer_.lookupTransform(tfHeadImuFrameName_, tfCameraOpticalFrameName_, timeStamp,
                                                   rclcpp::Duration::from_seconds(0.05));

            // world -> head_base (live IMU)
            auto Tw_h = tfBuffer_.lookupTransform(tfWorldFrameName_, tfHeadImuFrameName_, timeStamp,
                                                  rclcpp::Duration::from_seconds(0.05));

            // camera_optical -> controller (from LED pose)
            TransformStamped Tco_ctl;
            Tco_ctl.header.stamp = timeStamp;
            Tco_ctl.header.frame_id = tfCameraOpticalFrameName_;
            Tco_ctl.child_frame_id = tfControllerFrameName_;
            Tco_ctl.transform.translation.x = teleopPose.pose.position.x;
            Tco_ctl.transform.translation.y = teleopPose.pose.position.y;
            Tco_ctl.transform.translation.z = teleopPose.pose.position.z;
            Tco_ctl.transform.rotation =
                fuseControllerOrientation(teleopPose.pose.orientation, controllerOrientationBeta_);

            // Build RAW world pose
            auto Tw_ctl_raw =
                multiplyTF(multiplyTF(Tw_h, Th_co, tfWorldFrameName_, tfCameraOpticalFrameName_, timeStamp), Tco_ctl,
                           tfWorldFrameName_, "controller_raw_world", timeStamp);

            // publish raw if you want to visualize
            tfBroadcaster_->sendTransform(Tw_ctl_raw);

            // --- Compute full head transform delta (rotation + translation) ---
            // Current world->head_base
            tf2::Transform H_now;
            tf2::fromMsg(Tw_h.transform, H_now);

            // Neutral world->head_base
            tf2::Transform H_neutral;
            tf2::fromMsg(head0_.transform, H_neutral);

            // IMU->camera extrinsics (lever arm)
            tf2::Transform Hc;
            {
                const double d2r = M_PI / 180.0;
                tf2::Quaternion q;
                q.setRPY(camImuRollDeg_ * d2r, camImuPitchDeg_ * d2r, camImuYawDeg_ * d2r);
                Hc.setOrigin(tf2::Vector3(camImuTx_, camImuTy_, camImuTz_));
                Hc.setRotation(q);
            }

            // Compute camera pose at neutral and now
            tf2::Transform C0 = H_neutral * Hc; // world->camera at neutral head
            tf2::Transform Cnow = H_now * Hc;   // world->camera at current head

            // Delta to bring current camera back to neutral
            tf2::Transform Delta = C0 * Cnow.inverse();

            // Apply this *full* delta to the raw controller world pose
            tf2::Transform Traw;
            tf2::fromMsg(Tw_ctl_raw.transform, Traw);

            tf2::Transform Tcomp = Delta * Traw;

            // Publish compensated pose
            TransformStamped Tw_ctl_comp;
            Tw_ctl_comp.header.stamp = timeStamp;
            Tw_ctl_comp.header.frame_id = tfWorldFrameName_;
            Tw_ctl_comp.child_frame_id = "controller_comp_frame";
            Tw_ctl_comp.transform = tf2::toMsg(Tcomp);
            tfBroadcaster_->sendTransform(Tw_ctl_comp);

            // Apply fixed +90° rotation about Z to align with tool0 axes
            tf2::Quaternion q_rot;
            q_rot.setRPY(0, 0, -M_PI / 2.0); // 90 degrees about Z
            q_rot.normalize();

            TransformStamped Tw_ctl_aligned;
            Tw_ctl_aligned.header.stamp = timeStamp;
            Tw_ctl_aligned.header.frame_id = tfWorldFrameName_;
            Tw_ctl_aligned.child_frame_id = "controller_tool_aligned";

            // Compose: world->controller_tool_aligned = (world->controller_comp) * (controller_comp->aligned)
            tf2::Transform T_comp, T_rot;
            tf2::fromMsg(Tw_ctl_comp.transform, T_comp);
            T_rot.setIdentity();
            T_rot.setRotation(q_rot);

            tf2::Transform T_aligned = T_comp * T_rot;
            Tw_ctl_aligned.transform = tf2::toMsg(T_aligned);

            tfBroadcaster_->sendTransform(Tw_ctl_aligned);
        }
    }

    // void controllerPoseMsgCallback(const ControllerPoseMsg::SharedPtr msg)
    // {
    //     if (msg->header.frame_id != tfCameraOpticalFrameName_)
    //     {
    //         RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 2000,
    //                              "Pose frame_id is '%s' but expected '%s' — fix the publisher!",
    //                              msg->header.frame_id.c_str(), tfCameraOpticalFrameName_.c_str());
    //     }
    //
    //     PoseStamped teleopPose = filterAndPredictControllerPose(msg);
    //     const rclcpp::Time timeStamp = teleopPose.header.stamp;
    //
    //     TransformStamped t;
    //     t.header.stamp = timeStamp;
    //     t.header.frame_id = tfCameraOpticalFrameName_;
    //     t.child_frame_id = tfControllerFrameName_;
    //
    //     t.transform.translation.x = teleopPose.pose.position.x;
    //     t.transform.translation.y = teleopPose.pose.position.y;
    //     t.transform.translation.z = teleopPose.pose.position.z;
    //     t.transform.rotation = teleopPose.pose.orientation;
    //     tfBroadcaster_->sendTransform(t);
    //
    //     RCLCPP_INFO_ONCE(this->get_logger(), "Published frame %s with child %s", tfCameraOpticalFrameName_.c_str(),
    //                      tfControllerFrameName_.c_str());
    //
    //     // set the head neutral for rotation compenstation
    //     if (!haveHead0_)
    //     {
    //         setHeadNeutral(timeStamp);
    //     }
    //
    //     bool canTf = tfBuffer_.canTransform(tfHeadImuFrameName_, tfCameraOpticalFrameName_, timeStamp,
    //                                         rclcpp::Duration::from_seconds(0.05));
    //     if (haveHead0_ && canTf)
    //     {
    //         // head_base -> camera_optical
    //         auto Th_co = tfBuffer_.lookupTransform(tfHeadImuFrameName_, tfCameraOpticalFrameName_, timeStamp,
    //                                                rclcpp::Duration::from_seconds(0.05));
    //
    //         // world -> head_base (live IMU)
    //         auto Tw_h = tfBuffer_.lookupTransform(tfWorldFrameName_, tfHeadImuFrameName_, timeStamp,
    //                                               rclcpp::Duration::from_seconds(0.05));
    //
    //         // camera_optical -> controller (from LED pose)
    //         TransformStamped Tco_ctl;
    //         Tco_ctl.header.stamp = timeStamp;
    //         Tco_ctl.header.frame_id = tfCameraOpticalFrameName_;
    //         Tco_ctl.child_frame_id = tfControllerFrameName_;
    //         Tco_ctl.transform.translation.x = teleopPose.pose.position.x;
    //         Tco_ctl.transform.translation.y = teleopPose.pose.position.y;
    //         Tco_ctl.transform.translation.z = teleopPose.pose.position.z;
    //         Tco_ctl.transform.rotation =
    //             fuseControllerOrientation(teleopPose.pose.orientation, controllerOrientationBeta_);
    //
    //         // Build RAW world pose
    //         auto Tw_ctl_raw =
    //             multiplyTF(multiplyTF(Tw_h, Th_co, tfWorldFrameName_, tfCameraOpticalFrameName_, timeStamp), Tco_ctl,
    //                        tfWorldFrameName_, "controller_raw_world", timeStamp);
    //
    //         // publish raw if you want to visualize
    //         tfBroadcaster_->sendTransform(Tw_ctl_raw);
    //
    //         // Rotation-only compensation: dR = R0 * Rh^-1
    //         // tf2::Transform H_now, H_neutral, Traw;
    //         // tf2::fromMsg(Tw_h.transform, H_now);
    //         // tf2::fromMsg(head0_.transform, H_neutral);
    //         // tf2::fromMsg(Tw_ctl_raw.transform, Traw);
    //         //
    //         // tf2::Quaternion Rh = H_now.getRotation();
    //         // tf2::Quaternion R0 = H_neutral.getRotation();
    //         // tf2::Quaternion dR = R0 * Rh.inverse();
    //         // dR.normalize();
    //         //
    //         // tf2::Transform RotationDelta;
    //         // RotationDelta.setIdentity();
    //         // RotationDelta.setRotation(dR);
    //         //
    //         // // Apply only the rotation delta to the RAW world pose
    //         // tf2::Transform Tcomp = RotationDelta * Traw;
    //         //
    //         // TransformStamped Tw_ctl_comp;
    //         // Tw_ctl_comp.header.stamp = timeStamp;
    //         // Tw_ctl_comp.header.frame_id = tfWorldFrameName_;
    //         // Tw_ctl_comp.child_frame_id = "controller_comp_frame";
    //         // Tw_ctl_comp.transform = tf2::toMsg(Tcomp);
    //         // tfBroadcaster_->sendTransform(Tw_ctl_comp);
    //         // --- Compute full head transform delta (rotation + translation) ---
    //
    //         // Current world->head_base
    //         tf2::Transform H_now;
    //         tf2::fromMsg(Tw_h.transform, H_now);
    //
    //         // Neutral world->head_base
    //         tf2::Transform H_neutral;
    //         tf2::fromMsg(head0_.transform, H_neutral);
    //
    //         // IMU->camera extrinsics (lever arm)
    //         tf2::Transform Hc;
    //         {
    //             const double d2r = M_PI / 180.0;
    //             tf2::Quaternion q;
    //             q.setRPY(camImuRollDeg_ * d2r, camImuPitchDeg_ * d2r, camImuYawDeg_ * d2r);
    //             Hc.setOrigin(tf2::Vector3(camImuTx_, camImuTy_, camImuTz_));
    //             Hc.setRotation(q);
    //         }
    //
    //         // Compute camera pose at neutral and now
    //         tf2::Transform C0 = H_neutral * Hc; // world->camera at neutral head
    //         tf2::Transform Cnow = H_now * Hc;   // world->camera at current head
    //
    //         // Delta to bring current camera back to neutral
    //         tf2::Transform Delta = C0 * Cnow.inverse();
    //
    //         // Apply this *full* delta to the raw controller world pose
    //         tf2::Transform Traw;
    //         tf2::fromMsg(Tw_ctl_raw.transform, Traw);
    //
    //         tf2::Transform Tcomp = Delta * Traw;
    //
    //         // Publish compensated pose
    //         TransformStamped Tw_ctl_comp;
    //         Tw_ctl_comp.header.stamp = timeStamp;
    //         Tw_ctl_comp.header.frame_id = tfWorldFrameName_;
    //         Tw_ctl_comp.child_frame_id = "controller_comp_frame";
    //         Tw_ctl_comp.transform = tf2::toMsg(Tcomp);
    //         tfBroadcaster_->sendTransform(Tw_ctl_comp);
    //
    //         // Apply fixed +90° rotation about Z to align with tool0 axes
    //         tf2::Quaternion q_rot;
    //         q_rot.setRPY(0, 0, -M_PI / 2.0); // 90 degrees about Z
    //         q_rot.normalize();
    //
    //         TransformStamped Tw_ctl_aligned;
    //         Tw_ctl_aligned.header.stamp = timeStamp;
    //         Tw_ctl_aligned.header.frame_id = tfWorldFrameName_;
    //         Tw_ctl_aligned.child_frame_id = "controller_tool_aligned";
    //
    //         // Compose: world->controller_tool_aligned = (world->controller_comp) * (controller_comp->aligned)
    //         tf2::Transform T_comp, T_rot;
    //         tf2::fromMsg(Tw_ctl_comp.transform, T_comp);
    //         T_rot.setIdentity();
    //         T_rot.setRotation(q_rot);
    //
    //         tf2::Transform T_aligned = T_comp * T_rot;
    //         Tw_ctl_aligned.transform = tf2::toMsg(T_aligned);
    //
    //         tfBroadcaster_->sendTransform(Tw_ctl_aligned);
    //     }
    // }

    TransformStamped tfLookupWithFallback(const std::string &target_frame, const std::string &source_frame,
                                          const rclcpp::Time &time,
                                          const rclcpp::Duration timeout = rclcpp::Duration::from_nanoseconds(0)) const
    {
        TransformStamped rtnTransform;

        // in case the lookup is in the future, we fallback to the latest.
        // this is needed because the imu and pose messages are not synced.
        try
        {
            rtnTransform = tfBuffer_.lookupTransform(target_frame, source_frame, time, timeout);
        }
        catch (const tf2::ExtrapolationException &ex)
        {
            RCLCPP_WARN(this->get_logger(), "Extrapolation at t=%.6f, using latest instead", time.seconds());
            rtnTransform = tfBuffer_.lookupTransform(tfWorldFrameName_, tfHeadImuFrameName_, tf2::TimePointZero);
        }

        return rtnTransform;
    }

    PoseStamped filterAndPredictControllerPose(const ControllerPoseMsg::ConstSharedPtr controllerPose)
    {
        PoseStamped smoothedPose;
        smoothedPose.header = controllerPose->header;
        smoothedPose.pose = controllerPose->pose;

        if (lastSmoothedPose_)
        {
            // smooth position
            smoothedPose.pose.position.x =
                emaAlpha_ * controllerPose->pose.position.x + (1.0 - emaAlpha_) * lastSmoothedPose_->pose.position.x;
            smoothedPose.pose.position.y =
                emaAlpha_ * controllerPose->pose.position.y + (1.0 - emaAlpha_) * lastSmoothedPose_->pose.position.y;
            smoothedPose.pose.position.z =
                emaAlpha_ * controllerPose->pose.position.z + (1.0 - emaAlpha_) * lastSmoothedPose_->pose.position.z;

            // smooth orientation with SLERP
            Eigen::Quaterniond qCurr(controllerPose->pose.orientation.w, controllerPose->pose.orientation.x,
                                     controllerPose->pose.orientation.y, controllerPose->pose.orientation.z);

            Eigen::Quaterniond qLast(lastSmoothedPose_->pose.orientation.w, lastSmoothedPose_->pose.orientation.x,
                                     lastSmoothedPose_->pose.orientation.y, lastSmoothedPose_->pose.orientation.z);

            Eigen::Quaterniond qSmooth = qLast.slerp(emaAlpha_, qCurr);

            smoothedPose.pose.orientation.w = qSmooth.w();
            smoothedPose.pose.orientation.x = qSmooth.x();
            smoothedPose.pose.orientation.y = qSmooth.y();
            smoothedPose.pose.orientation.z = qSmooth.z();
        }
        // // update buffer
        lastSmoothedPose_ = std::make_shared<PoseStamped>(smoothedPose);

        return smoothedPose;
    }

    QuaternionMsg fuseControllerOrientation(const QuaternionMsg &ledPoseOrientation, const double beta)
    {
        if (imuControllerOrientation_)
        {
            Eigen::Quaterniond qIMU(imuControllerOrientation_->w(), imuControllerOrientation_->x(),
                                    imuControllerOrientation_->y(), imuControllerOrientation_->z());

            Eigen::Quaterniond qLED(ledPoseOrientation.w, ledPoseOrientation.x, ledPoseOrientation.y,
                                    ledPoseOrientation.z);

            // Compute relative rotation between LED and IMU
            // ΔR = R_LED^-1 * R_IMU
            Eigen::Quaterniond qDelta = qLED.inverse() * qIMU;

            // Interpolate identity -> delta
            Eigen::Quaterniond deltaInterp = Eigen::Quaterniond::Identity().slerp(beta, qDelta);

            // Apply correction in LED frame
            Eigen::Quaterniond qFused = qLED * deltaInterp;
            qFused.normalize();

            auto fusedOrientation = tf2::Quaternion(qFused.x(), qFused.y(), qFused.z(), qFused.w());
            return tf2::toMsg(fusedOrientation);
        }
        else
        {
            return ledPoseOrientation;
        }
    }

    // void imuHatMSgCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    // {
    //     const double d2r = M_PI / 180.0;
    //
    //     // 1) raw IMU -> sensor quaternion
    //     tf2::Quaternion qSensor;
    //     tf2::fromMsg(msg->orientation, qSensor);
    //     qSensor.normalize();
    //
    //     // Convert to Eigen for axis remap
    //     Eigen::Quaterniond qEig(qSensor.w(), qSensor.x(), qSensor.y(), qSensor.z());
    //     Eigen::Matrix3d R_A = qEig.toRotationMatrix();
    //
    //     // Axis permutation (swap Y and Z)
    //     // Rotation matrix:
    //     // 1 0 0
    //     // 0 0 1
    //     // 0 1 0
    //     Eigen::Matrix3d M;
    //     M << 1, 0, 0, 0, 0, 1, 0, 1, 0;
    //
    //     // Apply remap
    //     Eigen::Matrix3d R_B = M * R_A * M.transpose();
    //     Eigen::Quaterniond qEigB(R_B);
    //
    //     // Convert back to tf2
    //     tf2::Quaternion qRemap(qEigB.x(), qEigB.y(), qEigB.z(), qEigB.w());
    //     qRemap.normalize();
    //
    //     // 3) TRIM: small neutral offsets so head_base ≈ world at neutral
    //     const double trimRollDeg = imuTrimRoll_;
    //     const double trimPitchDeg = imuTrimPitch_;
    //     const double trimYawDeg = imuTrimYaw_;
    //     tf2::Quaternion qTrim;
    //     qTrim.setRPY(trimRollDeg * d2r, trimPitchDeg * d2r, trimYawDeg * d2r);
    //     qTrim.normalize();
    //     // 4) Compose: world->head = world->sensor * (sensor->head)
    //     // (Apply MOUNT first to fix axes, then TRIM for small zeroing.)
    //     tf2::Quaternion qHead = qRemap * qTrim;
    //     qHead.normalize();
    //
    //     geometry_msgs::msg::TransformStamped t;
    //     t.header.stamp = msg->header.stamp;
    //     t.header.frame_id = tfWorldFrameName_;
    //     t.child_frame_id = tfHeadImuFrameName_;
    //     t.transform.translation.x = 0.0;
    //     t.transform.translation.y = 0.0;
    //     t.transform.translation.z = 0.0;
    //     t.transform.rotation = tf2::toMsg(qHead);
    //     tfBroadcaster_->sendTransform(t);
    //
    //     RCLCPP_INFO_ONCE(this->get_logger(), "Published frame %s with child %s", tfWorldFrameName_.c_str(),
    //                      tfHeadImuFrameName_.c_str());
    //
    //     // double r, p, y;
    //     // tf2::Matrix3x3(qHead).getRPY(r, p, y);
    //     // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "head_base RPY [deg]  roll=%.2f  pitch=%.2f
    //     yaw=%.2f",
    //     //                      r * 180.0 / M_PI, p * 180.0 / M_PI, y * 180.0 / M_PI);
    // }

    void imuControllerMSgCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // raw IMU -> sensor quaternion
        tf2::Quaternion qSensor;
        tf2::fromMsg(msg->orientation, qSensor);
        qSensor.normalize();

        // Convert to Eigen for axis remap
        Eigen::Quaterniond qEig(qSensor.w(), qSensor.x(), qSensor.y(), qSensor.z());
        Eigen::Matrix3d R_A = qEig.toRotationMatrix();

        // Axis permutation (swap X and Y to match controller)
        // Rotation matrix:
        // 0 1 0
        // 1 0 0
        // 0 0 1
        Eigen::Matrix3d M;
        M << 0, 1, 0, 1, 0, 0, 0, 0, 1;

        // Apply remap
        Eigen::Matrix3d R_B = M * R_A * M.transpose();
        Eigen::Quaterniond qEigB(R_B);

        // Convert back to tf2
        tf2::Quaternion qRemap(qEigB.x(), qEigB.y(), qEigB.z(), qEigB.w());
        qRemap.normalize();

        // cache orientation for controller fusion
        imuControllerOrientation_ = qRemap;

        RCLCPP_INFO_ONCE(this->get_logger(), "Receiving controller imu data...");
    }

    void controllerPressedCallback(const ControllerPressedMsg::SharedPtr msg)
    {
        bool buttonState = msg->is_pressed;
        if (buttonState && !lastButtonState_)
        {
            // reset head reference on teleop engage
            setHeadNeutral(this->now());
            RCLCPP_INFO(this->get_logger(), "Teleop engaged, head neutral reset.");
        }

        lastButtonState_ = buttonState;
    }

    void publishStaticImuCamera()
    {
        const double d2r = M_PI / 180.0;
        tf2::Quaternion q;
        q.setRPY(camImuRollDeg_ * d2r, camImuPitchDeg_ * d2r, camImuYawDeg_ * d2r);
        q.normalize();

        geometry_msgs::msg::TransformStamped st;
        st.header.stamp = this->now();
        st.header.frame_id = tfHeadImuFrameName_;
        st.child_frame_id = tfCameraFrameName_;
        st.transform.translation.x = camImuTx_;
        st.transform.translation.y = camImuTy_;
        st.transform.translation.z = camImuTz_;
        st.transform.rotation = tf2::toMsg(q);
        tfStaticBroadcaster_->sendTransform(st);
        RCLCPP_INFO(get_logger(), "Published static TF %s -> %s  t=(%.3f,%.3f,%.3f) rpy=(%.1f,%.1f,%.1f)deg",
                    tfHeadImuFrameName_.c_str(), tfCameraFrameName_.c_str(), camImuTx_, camImuTy_, camImuTz_,
                    camImuRollDeg_, camImuPitchDeg_, camImuYawDeg_);
    }

    void publishStaticCameraToOptical()
    {
        // camera_frame -> camera_optical_frame  (REP-103)
        double roll = -M_PI / 2.0;
        double pitch = 0.0;
        double yaw = -M_PI / 2.0;
        tf2::Quaternion qOpt;
        qOpt.setRPY(roll, pitch, yaw);

        geometry_msgs::msg::TransformStamped st2;
        st2.header.stamp = this->now();
        st2.header.frame_id = tfCameraFrameName_;
        st2.child_frame_id = tfCameraOpticalFrameName_;
        st2.transform.rotation = tf2::toMsg(qOpt);
        tfStaticBroadcaster_->sendTransform(st2);

        RCLCPP_INFO(get_logger(), "Published static TF %s -> %s  t=(%.3f,%.3f,%.3f) rpy=(%.1f,%.1f,%.1f)deg",
                    tfCameraFrameName_.c_str(), tfCameraOpticalFrameName_.c_str(), 0.0, 0.0, 0.0, roll, pitch, yaw);
    }

    void setHeadNeutral(const rclcpp::Time &t)
    {
        if (tfBuffer_.canTransform(tfWorldFrameName_, tfHeadImuFrameName_, tf2::TimePointZero))
        {
            head0_ = tfBuffer_.lookupTransform(tfWorldFrameName_, tfHeadImuFrameName_, tf2::TimePointZero);
            head0_.header.stamp = t;
            haveHead0_ = true;
            RCLCPP_INFO(get_logger(), "Head neutral captured.");
        }
        else
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for TF %s->%s ...",
                                 tfWorldFrameName_.c_str(), tfHeadImuFrameName_.c_str());
            return;
        }
    }

    geometry_msgs::msg::TransformStamped multiplyTF(const geometry_msgs::msg::TransformStamped &ab,
                                                    const geometry_msgs::msg::TransformStamped &bc,
                                                    const std::string &a_frame, const std::string &c_frame,
                                                    const rclcpp::Time &stamp)
    {
        tf2::Transform Tab, Tbc;
        tf2::fromMsg(ab.transform, Tab);
        tf2::fromMsg(bc.transform, Tbc);
        tf2::Transform Tac = Tab * Tbc;
        geometry_msgs::msg::TransformStamped out;
        out.header.stamp = stamp;
        out.header.frame_id = a_frame;
        out.child_frame_id = c_frame;
        out.transform = tf2::toMsg(Tac);
        return out;
    }

    rcl_interfaces::msg::SetParametersResult setParametersCallback(const std::vector<rclcpp::Parameter> &params)
    {
        bool extrinsicParamsTouched = false;
        for (const auto &param : params)
        {
            if (param.get_name() == "imu_to_camera.tx")
            {
                camImuTx_ = param.as_double();
                extrinsicParamsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.ty")
            {
                camImuTy_ = param.as_double();
                extrinsicParamsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.tz")
            {
                camImuTz_ = param.as_double();
                extrinsicParamsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.roll_deg")
            {
                camImuRollDeg_ = param.as_double();
                extrinsicParamsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.pitch_deg")
            {
                camImuPitchDeg_ = param.as_double();
                extrinsicParamsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.yaw_deg")
            {
                camImuYawDeg_ = param.as_double();
                extrinsicParamsTouched = true;
            }
            else if (param.get_name() == "imu_trim.roll_deg")
            {
                imuTrimRoll_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "Updated param %s to %f", param.get_name().c_str(), param.as_double());
            }
            else if (param.get_name() == "imu_trim.pitch_deg")
            {
                imuTrimPitch_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "Updated param %s to %f", param.get_name().c_str(), param.as_double());
            }
            else if (param.get_name() == "imu_trim.yaw_deg")
            {
                imuTrimYaw_ = param.as_double();
                RCLCPP_INFO(this->get_logger(), "Updated param %s to %f", param.get_name().c_str(), param.as_double());
            }

            if (extrinsicParamsTouched)
            {
                RCLCPP_INFO(this->get_logger(), "Updated parameter: %s to %f", param.get_name().c_str(),
                            param.as_double());
            }
        }

        if (extrinsicParamsTouched)
        {
            publishStaticImuCamera();
        }

        // return obj
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        result.reason = "success";
        return result;
    }
};
} // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<teleop_tracking::TfSensorPublisherNode>());
    rclcpp::shutdown();
    return 0;
}
