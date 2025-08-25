#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/float32.hpp"
#include <Eigen/Dense>
#include <chrono>
#include <cstdio>
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <memory>
#include <motion_estimation/base_led_motion_estimator.hpp>
#include <motion_estimation/faessler_led_motion_estimator.hpp>
#include <motion_estimation/led_motion_estimator_interface.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
static const std::string NODE_NAME = "rpi_led_node";
static const std::string VIDEO_PIPELINE = "libcamerasrc ! video/x-raw,framerate=30/1,format=RGB,width=640,height=480 ! "
                                          "videoconvert ! video/x-raw,format=BGR ! appsink";

}; // namespace

namespace teleop_tracking
{
class RpiLedTrackingNode : public rclcpp::Node
{
  private:
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr posePublisher_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr reprojectionErrorPublisher_;
    image_transport::Publisher debugImagePublisher_;
    std::unique_ptr<ILedMotionEstimator> ledMotionEstimator_;
    rclcpp::TimerBase::SharedPtr videoUpdateTimer_;
    rclcpp::TimerBase::SharedPtr debugImageTimer_;
    cv::VideoCapture video_;
    cv::Mat debugFrame_;
    bool imageDebug_;

  public:
    RpiLedTrackingNode() : Node(NODE_NAME)
    {
        // params
        this->declare_parameter<std::string>("led_tracker", "base"); // default is "base"
        std::string ledTrackerAlgo = this->get_parameter("led_tracker").as_string();
        this->declare_parameter<bool>("image_debug", true);
        imageDebug_ = this->get_parameter("image_debug").as_bool();

        LedMotionEstimatorConfig config;
        config.hsvUpperBound = cv::Scalar(180, 48, 255);
        config.hsvLowerBound = cv::Scalar(0, 0, 200);
        config.ledCoords = {
            {0.0f, 0.0f, 0.0f},      // top LED
            {-35.0f, 6.0f, -5.0f},   // middle row
            {17.0f, 19.0f, -12.0f},  // middle row
            {-28.0f, 30.0f, -17.0f}, // bottom row
            {40.0f, 40.0f, -22.0f},  // bottom row
        }; // coordinates in mm

        std::string packagePath = ament_index_cpp::get_package_share_directory("rpi_teleop_nodes");
        std::string calibFilePath = packagePath + "/camera_calibration.yaml";
        config.calibrationParametersPath = calibFilePath;

        // initialize selected LED tracker
        if (ledTrackerAlgo == "base")
        {
            ledMotionEstimator_ = std::make_unique<BaseLedMotionEstimator>(config, this->get_logger());
        }
        else if (ledTrackerAlgo == "faessler")
        {
            ledMotionEstimator_ = std::make_unique<FaesslerLedMotionEstimator>(config, this->get_logger());
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Unrecognized LED tracking algorithm: %s", ledTrackerAlgo.c_str());
            rclcpp::shutdown();
        }
        RCLCPP_INFO(this->get_logger(), "Using LED tracking algorithm: %s", ledTrackerAlgo.c_str());

        // define publishers
        posePublisher_ =
            this->create_publisher<geometry_msgs::msg::PoseStamped>("/rpi_led/pose", rclcpp::SensorDataQoS());
        reprojectionErrorPublisher_ = this->create_publisher<std_msgs::msg::Float32>("/rpi_led/reprojection_error", 10);

        RCLCPP_INFO(this->get_logger(), "TeleopTrackingNode successfully initialized.");

        video_.open(VIDEO_PIPELINE, cv::CAP_GSTREAMER);
        if (!video_.isOpened())
        {
            throw std::runtime_error("Failed to open video pipeline!");
            rclcpp::shutdown();
        }

        // Timer for updating video stream at ~30 Hz
        videoUpdateTimer_ = this->create_wall_timer(std::chrono::milliseconds(33), // ~30 FPS
                                                    std::bind(&RpiLedTrackingNode::onVideoUpdate, this));

        RCLCPP_INFO(this->get_logger(), "Waiting for first video frame...");
    }

    void initialize()
    {
        // Timer for publishing what the camera sees once a second
        if (imageDebug_)
        {
            // Note: due to use of shared_from_this() this cannot be in the constructor
            // to avoid bad_weak_ptr error
            image_transport::ImageTransport it(shared_from_this());
            debugImagePublisher_ = it.advertise("/rpi_led/debug_image", 1);
            debugImageTimer_ = this->create_wall_timer(std::chrono::seconds(1),
                                                       std::bind(&RpiLedTrackingNode::publishDebugImage, this));
        }
    }

  private:
    void onVideoUpdate()
    {
        cv::Mat frame;
        if (!video_.read(frame))
        {
            RCLCPP_WARN(this->get_logger(), "Failed to read frame. Skipping frame...");
            return;
        }

        // flip the frame since camera is mounted upside down
        cv::Mat flippedFrame;
        cv::flip(frame, flippedFrame, -1); // Flip both vertically and horizontally (180° rotation)

        // immediately get timestamp after video read
        auto timestamp = this->now();

        TrackingResult trackingResult = ledMotionEstimator_->update(flippedFrame, imageDebug_);
        if (trackingResult.success)
        {
            const cv::Mat translation = ledMotionEstimator_->getTranslation();
            const cv::Mat rotation = ledMotionEstimator_->getRotation();

            // convert rvec to quaternion
            Eigen::Quaterniond Q = rvecToQuaternion(rotation);

            // NOTE: rvec, tvec from solvePnP (object->camera)
            // we want to publish camera -> object for tf frames!
            // convert matrices to Eigen
            // cv::Mat Rcv;
            // cv::Rodrigues(rotation, Rcv);
            // Eigen::Matrix3d R_oc; // object->camera
            // cv::cv2eigen(Rcv, R_oc);
            Eigen::Vector3d t_oc(translation.at<double>(0), translation.at<double>(1),
                                 translation.at<double>(2)); // object -> camera

            // Invert to get camera -> controller (object) for TF
            // Eigen::Matrix3d R_co = R_oc.transpose();
            // Eigen::Vector3d t_co = -R_co * t_oc;

            // // *** Fix axes: X&Y flipped -> rotate 180° about Z ***
            // Eigen::AngleAxisd flipZ(M_PI, Eigen::Vector3d::UnitZ());
            // Eigen::Matrix3d C = flipZ.toRotationMatrix();
            //
            // R_co = C * R_co;
            // t_co = C * t_co;

            // Convert to quaternion (now camera -> object)
            // Eigen::Quaterniond Q_co(R_co);

            // header data
            std::string frameId = "camera_optical_frame";

            // construct pose message
            geometry_msgs::msg::PoseStamped poseMsg;
            poseMsg.header.stamp = timestamp;
            poseMsg.header.frame_id = frameId;
            poseMsg.pose.position.x = t_oc.x();
            poseMsg.pose.position.y = t_oc.y();
            poseMsg.pose.position.z = t_oc.z();
            poseMsg.pose.orientation.x = Q.x();
            poseMsg.pose.orientation.y = Q.y();
            poseMsg.pose.orientation.z = Q.z();
            poseMsg.pose.orientation.w = Q.w();
            //
            //
            // poseMsg.pose.position.x = t_co.x();
            // poseMsg.pose.position.y = t_co.y();
            // poseMsg.pose.position.z = t_co.z();
            // poseMsg.pose.orientation.x = Q_co.x();
            // poseMsg.pose.orientation.y = Q_co.y();
            // poseMsg.pose.orientation.z = Q_co.z();
            // poseMsg.pose.orientation.w = Q_co.w();

            // construct reprojection error message
            std_msgs::msg::Float32 reprErrMsg;
            reprErrMsg.data = static_cast<float>(trackingResult.reprojectionErr); // or any float value

            // publish all messages
            posePublisher_->publish(poseMsg);
            reprojectionErrorPublisher_->publish(reprErrMsg);

            // RCLCPP_DEBUG(this->get_logger(), "Publishing pose estimate with mean reprojection error: %f px",
            //              trackingResult.reprojectionErr);
            RCLCPP_INFO_THROTTLE(this->get_logger(), *(this->get_clock()), 1000,
                                 "Publishing pose estimate with mean reprojection error: %f px",
                                 trackingResult.reprojectionErr);
        }
        else if (!trackingResult.success)
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *(this->get_clock()), 1000,
                                 "LED Pose estimation failed for frame!");
        }

        if (imageDebug_)
        {
            if (trackingResult.debugVideoFrame)
            {
                debugFrame_ = *(trackingResult.debugVideoFrame);
            }
            else
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *(this->get_clock()), 1000,
                                     "Debug is enabled but no debug video frame!");
            }
        }
    }

    void publishDebugImage()
    {
        // Convert cv::Mat to ROS image message
        std_msgs::msg::Header header;
        header.stamp = this->now();
        header.frame_id = "camera_optical_frame";

        sensor_msgs::msg::Image::SharedPtr imgMsg = cv_bridge::CvImage(header, "bgr8", debugFrame_).toImageMsg();
        debugImagePublisher_.publish(imgMsg);
    }

    Eigen::Quaterniond rvecToQuaternion(const cv::Mat &rvec)
    {
        cv::Mat R;
        cv::Rodrigues(rvec, R);
        Eigen::Matrix3d rot;
        cv::cv2eigen(R, rot);
        Eigen::Quaterniond q(rot);
        return q;
    }

}; // namespace teleop_tracking
}; // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<teleop_tracking::RpiLedTrackingNode>();
    node->initialize();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
