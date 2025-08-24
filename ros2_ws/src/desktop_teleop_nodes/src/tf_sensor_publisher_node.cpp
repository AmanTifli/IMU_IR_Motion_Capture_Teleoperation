#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32.hpp"
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

namespace // constants
{
static const std::string NODE_NAME = "tf_sensor_publisher";
static const std::string RPI_POSE_TOPIC = "/rpi_led/pose";
static const std::string RPI_REPROJECTION_ERR_TOPIC = "/rpi_led/reprojection_error";
static const std::string RPI_HAT_IMU_TOPIC = "/rpi_imu/hat";
}; // namespace

namespace teleop_tracking
{
using std::placeholders::_1;

class TfSensorPublisherNode : public rclcpp::Node
{
  private:
    // subscribers for IR-LED messages
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr ledPoseSubscriber_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr ledReprojectionErrorSubscriber_;

    // subscrubers for IMU messages
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imuMessageSubscriber_;

    // TF
    std::shared_ptr<tf2_ros::TransformBroadcaster> tfBroadcaster_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tfStaticBroadcaster_;

    // frame names
    std::string tfWorldFrameName_;
    std::string tfHeadImuFrameName_;
    std::string tfCameraFrameName_;
    std::string tfCameraOpticalFrameName_;
    std::string tfControllerFrameName_;

    // extrinsics
    double camImuTx_, camImuTy_, camImuTz_, camImuRollDeg_, camImuPitchDeg_, camImuYawDeg_;
    OnSetParametersCallbackHandle::SharedPtr callbackHandle_;

  public:
    TfSensorPublisherNode() : rclcpp::Node(NODE_NAME)
    {
        // Frames
        tfWorldFrameName_ = this->declare_parameter<std::string>("world_frame", "operator_world");
        tfHeadImuFrameName_ = this->declare_parameter<std::string>("head_frame", "head_base");
        tfCameraFrameName_ = this->declare_parameter<std::string>("camera_frame", "camera_frame");
        tfCameraOpticalFrameName_ =
            this->declare_parameter<std::string>("camera_optical_frame", "camera_optical_frame");
        tfControllerFrameName_ = this->declare_parameter<std::string>("controller_frame", "controller_frame");

        // IMU->camera extrinsics
        camImuTx_ = this->declare_parameter<double>("imu_to_camera.tx", 0.0);
        camImuTy_ = this->declare_parameter<double>("imu_to_camera.ty", 0.0);
        camImuTz_ = this->declare_parameter<double>("imu_to_camera.tz", 0.0);
        camImuRollDeg_ = this->declare_parameter<double>("imu_to_camera.roll_deg", 0.0);
        camImuPitchDeg_ = this->declare_parameter<double>("imu_to_camera.pitch_deg", 0.0);
        camImuYawDeg_ = this->declare_parameter<double>("imu_to_camera.yaw_deg", 0.0);

        // initialize subscribers
        ledPoseSubscriber_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            RPI_POSE_TOPIC, rclcpp::SensorDataQoS(), std::bind(&TfSensorPublisherNode::ledPoseMsgCallback, this, _1));
        ledReprojectionErrorSubscriber_ = create_subscription<std_msgs::msg::Float32>(
            RPI_REPROJECTION_ERR_TOPIC, 10,
            std::bind(&TfSensorPublisherNode::ledReprojectionErrorMsgCallback, this, _1));
        imuMessageSubscriber_ = create_subscription<sensor_msgs::msg::Imu>(
            RPI_HAT_IMU_TOPIC, rclcpp::SensorDataQoS(), std::bind(&TfSensorPublisherNode::imuHatMSgCallback, this, _1));

        // init tf broadcasters
        tfStaticBroadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
        tfBroadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        // send static frames
        publishStaticImuCamera();
        publishStaticCameraToOptical();

        // callback for changing imu -> camera extrinsics
        callbackHandle_ =
            this->add_on_set_parameters_callback(std::bind(&TfSensorPublisherNode::setParametersCallback, this, _1));
    }

  private:
    void ledPoseMsgCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        if (msg->header.frame_id != tfCameraOpticalFrameName_)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 2000,
                                 "Pose frame_id is '%s' but expected '%s' — fix the publisher!",
                                 msg->header.frame_id.c_str(), tfCameraOpticalFrameName_.c_str());
        }

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = msg->header.stamp;
        t.header.frame_id = tfCameraOpticalFrameName_;
        t.child_frame_id = tfControllerFrameName_;

        // poses are in mm and must be scaled to m
        const double scale = 0.001;
        t.transform.translation.x = msg->pose.position.x * scale;
        t.transform.translation.y = msg->pose.position.y * scale;
        t.transform.translation.z = msg->pose.position.z * scale;
        t.transform.rotation = msg->pose.orientation;
        tfBroadcaster_->sendTransform(t);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 3000, "Published frame %s with child %s",
                             tfCameraOpticalFrameName_.c_str(), tfControllerFrameName_.c_str());
    }

    void ledReprojectionErrorMsgCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        // TODO: data logging for analysis
        RCLCPP_DEBUG(this->get_logger(), "Reprojection error from LED: %f", msg->data);
    }

    void imuHatMSgCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        const double d2r = M_PI / 180.0;

        // 1) raw IMU -> sensor quaternion
        tf2::Quaternion qSensor;
        tf2::fromMsg(msg->orientation, qSensor);
        qSensor.normalize();

        // 2) MOUNT: sensor -> head axes (big 90° fixes)
        const double mountRollDeg = 90.0;
        tf2::Quaternion qMount;
        qMount.setRPY(mountRollDeg * d2r, 0, 0);
        qMount.normalize();

        // 3) TRIM: small neutral offsets so head_base ≈ world at neutral
        const double trimRollDeg = +0.99;
        const double trimPitchDeg = -4.84;
        const double trimYawDeg = -3.28;
        tf2::Quaternion qTrim;
        qTrim.setRPY(trimRollDeg * d2r, trimPitchDeg * d2r, trimYawDeg * d2r);
        qTrim.normalize();

        // 4) Compose: world->head = world->sensor * (sensor->head)
        // (Apply MOUNT first to fix axes, then TRIM for small zeroing.)
        tf2::Quaternion qHead = qSensor * qMount * qTrim;
        qHead.normalize();

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = msg->header.stamp;
        t.header.frame_id = tfWorldFrameName_;
        t.child_frame_id = tfHeadImuFrameName_; // set this param to "head_base"
        t.transform.translation.x = 0.0;
        t.transform.translation.y = 0.0;
        t.transform.translation.z = 0.0;
        t.transform.rotation = tf2::toMsg(qHead);
        tfBroadcaster_->sendTransform(t);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 3000, "Published frame %s with child %s",
                             tfWorldFrameName_.c_str(), tfHeadImuFrameName_.c_str());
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
        tf2::Quaternion qOpt;
        qOpt.setRPY(-M_PI / 2, 0.0, -M_PI / 2);

        geometry_msgs::msg::TransformStamped st2;
        st2.header.stamp = now();
        st2.header.frame_id = tfCameraFrameName_;
        st2.child_frame_id = tfCameraOpticalFrameName_;
        st2.transform.rotation = tf2::toMsg(qOpt);
        tfStaticBroadcaster_->sendTransform(st2);
    }

    rcl_interfaces::msg::SetParametersResult setParametersCallback(const std::vector<rclcpp::Parameter> &params)
    {
        bool paramsTouched = false;
        for (const auto &param : params)
        {
            if (param.get_name() == "imu_to_camera.tx")
            {
                camImuTx_ = param.as_double();
                paramsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.ty")
            {
                camImuTy_ = param.as_double();
                paramsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.tz")
            {
                camImuTz_ = param.as_double();
                paramsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.roll_deg")
            {
                camImuRollDeg_ = param.as_double();
                paramsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.pitch_deg")
            {
                camImuPitchDeg_ = param.as_double();
                paramsTouched = true;
            }
            else if (param.get_name() == "imu_to_camera.yaw_deg")
            {
                camImuYawDeg_ = param.as_double();
                paramsTouched = true;
            }
        }

        if (paramsTouched)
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
