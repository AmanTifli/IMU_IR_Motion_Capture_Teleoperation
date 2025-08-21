#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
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
    std::string worldFrameName_;
    std::string headFrameName_;
    std::string cameraFrameName_;
    std::string controllerFrameName_;

    // extrinsics
    double tx_, ty_, tz_, rollDeg_, pitchDeg_, yawDeg_;

  public:
    TfSensorPublisherNode() : rclcpp::Node(NODE_NAME)
    {
        // Frames
        worldFrameName_ = this->declare_parameter<std::string>("world_frame", "operator_world");
        headFrameName_ = this->declare_parameter<std::string>("head_frame", "head_imu");
        cameraFrameName_ = this->declare_parameter<std::string>("camera_frame", "camera_frame");
        controllerFrameName_ = this->declare_parameter<std::string>("controller_frame", "controller_frame");

        // IMU->camera extrinsics
        tx_ = this->declare_parameter<double>("imu_to_camera.tx", 0.0);
        ty_ = this->declare_parameter<double>("imu_to_camera.ty", 0.0);
        tz_ = this->declare_parameter<double>("imu_to_camera.tz", 0.0);
        rollDeg_ = this->declare_parameter<double>("imu_to_camera.roll_deg", 0.0);
        pitchDeg_ = this->declare_parameter<double>("imu_to_camera.pitch_deg", 0.0);
        yawDeg_ = this->declare_parameter<double>("imu_to_camera.yaw_deg", 0.0);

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

        // send static frame
        publishStaticImuramera(tx_, ty_, tz_, rollDeg_, pitchDeg_, yawDeg_);
    }

  private:
    void ledPoseMsgCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        if (msg->header.frame_id != cameraFrameName_)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 2000,
                                 "Pose frame_id is '%s' but expected '%s' — fix the publisher!",
                                 msg->header.frame_id.c_str(), cameraFrameName_.c_str());
        }

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = msg->header.stamp;
        t.header.frame_id = cameraFrameName_;
        t.child_frame_id = controllerFrameName_;

        // poses are in mm and must be scaled to m
        const double scale = 0.001;
        t.transform.translation.x = msg->pose.position.x * scale;
        t.transform.translation.y = msg->pose.position.y * scale;
        t.transform.translation.z = msg->pose.position.z * scale;
        t.transform.rotation = msg->pose.orientation;
        tfBroadcaster_->sendTransform(t);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 1000, "Published frame %s with child %s",
                             cameraFrameName_.c_str(), controllerFrameName_.c_str());
    }

    void ledReprojectionErrorMsgCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        // TODO: data logging for analysis
        RCLCPP_DEBUG(this->get_logger(), "Reprojection error from LED: %f", msg->data);
    }

    void imuHatMSgCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        tf2::Quaternion q;
        tf2::fromMsg(msg->orientation, q);
        q.normalize();

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = msg->header.stamp; // use sensor time
        t.header.frame_id = worldFrameName_;
        t.child_frame_id = headFrameName_;
        t.transform.translation.x = 0.0;
        t.transform.translation.y = 0.0;
        t.transform.translation.z = 0.0;
        t.transform.rotation = tf2::toMsg(q);
        tfBroadcaster_->sendTransform(t);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 1000, "Published frame %s with child %s",
                             worldFrameName_.c_str(), headFrameName_.c_str());
    }

    void publishStaticImuramera(double tx, double ty, double tz, double roll_deg, double pitch_deg, double yaw_deg)
    {
        const double d2r = M_PI / 180.0;
        tf2::Quaternion q;
        q.setRPY(roll_deg * d2r, pitch_deg * d2r, yaw_deg * d2r);
        q.normalize();

        geometry_msgs::msg::TransformStamped st;
        st.header.stamp = now();
        st.header.frame_id = headFrameName_;
        st.child_frame_id = cameraFrameName_;
        st.transform.translation.x = tx;
        st.transform.translation.y = ty;
        st.transform.translation.z = tz;
        st.transform.rotation = tf2::toMsg(q);
        tfStaticBroadcaster_->sendTransform(st);
        RCLCPP_INFO(get_logger(), "Published static TF %s -> %s  t=(%.3f,%.3f,%.3f) rpy=(%.1f,%.1f,%.1f)deg",
                    headFrameName_.c_str(), cameraFrameName_.c_str(), tx, ty, tz, roll_deg, pitch_deg, yaw_deg);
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
