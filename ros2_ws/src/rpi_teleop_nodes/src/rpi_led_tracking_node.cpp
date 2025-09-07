#include "ament_index_cpp/get_package_share_directory.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "teleop_messages/msg/controller_pose.hpp"
#include "teleop_messages/msg/led_pose_profiling.hpp"
#include <Eigen/Dense>
#include <chrono>
#include <cstdio>
#include <ctime>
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
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <teleop_messages/msg/controller_pose.hpp>

namespace
{
static const std::string NODE_NAME = "rpi_led_node";
// static const std::string VIDEO_PIPELINE =
//     "libcamerasrc ! video/x-raw,format=BGR,width=640,height=480,framerate=5892/100 ! appsink";
static const std::string VIDEO_PIPELINE =
    "libcamerasrc ! video/x-raw,format=BGR,width=1280,height=960,framerate=43/1 ! appsink";

const std::string PUBLISH_FRAME_ID = "camera_optical_frame";
const std::string PROFILING_TOPIC_NAME = "/rpi_led/profiling";

}; // namespace

namespace teleop_tracking
{
using ControllerPoseMsg = teleop_messages::msg::ControllerPose;
using LedPoseProfilingMsg = teleop_messages::msg::LedPoseProfiling;

class RpiLedTrackingNode : public rclcpp::Node
{
  private:
    rclcpp::Publisher<ControllerPoseMsg>::SharedPtr posePublisher_;
    rclcpp::Publisher<LedPoseProfilingMsg>::SharedPtr profilingPublisher_;
    image_transport::Publisher debugImagePublisher_;
    std::unique_ptr<ILedMotionEstimator> ledMotionEstimator_;
    rclcpp::TimerBase::SharedPtr videoUpdateTimer_;
    rclcpp::TimerBase::SharedPtr debugImageTimer_;
    cv::VideoCapture video_;
    cv::Mat debugFrame_;
    bool imageDebug_;
    double reprojectionErrorMaximum_;
    long frameCount_ = 0;
    rclcpp::Time lastFpsTime_;

  public:
    RpiLedTrackingNode() : Node(NODE_NAME)
    {
        // params
        this->declare_parameter<std::string>("led_tracker", "base"); // default is "base"
        std::string ledTrackerAlgo = this->get_parameter("led_tracker").as_string();
        imageDebug_ = this->declare_parameter<bool>("image_debug", true);
        reprojectionErrorMaximum_ = this->declare_parameter<double>("reproj_err_max", 5.0);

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
        posePublisher_ = this->create_publisher<ControllerPoseMsg>("/rpi_led/pose", rclcpp::SensorDataQoS());
        profilingPublisher_ = this->create_publisher<LedPoseProfilingMsg>(PROFILING_TOPIC_NAME, 10);

        RCLCPP_INFO(this->get_logger(), "TeleopTrackingNode successfully initialized.");

        video_.open(VIDEO_PIPELINE, cv::CAP_GSTREAMER);
        if (!video_.isOpened())
        {
            throw std::runtime_error("Failed to open video pipeline!");
            rclcpp::shutdown();
        }
        RCLCPP_INFO(this->get_logger(), "Video pipeline: %s", VIDEO_PIPELINE.c_str());

        // // Timer for updating video stream at given Hz
        // double targetFps = 43.0;
        // int periodMs = static_cast<int>(1000.0 / targetFps);
        // videoUpdateTimer_ = this->create_wall_timer(std::chrono::milliseconds(periodMs),
        //                                             std::bind(&RpiLedTrackingNode::onVideoUpdate, this));

        RCLCPP_INFO(this->get_logger(), "Waiting for first video frame...");
    }

    void initialize()
    {
        // Timer for publishing what the camera sees once a second
        if (imageDebug_)
        {
            // Configure compression parameters
            this->declare_parameter<int>("/rpi_led/debug_image/compressed/jpeg_quality", 20);
            this->set_parameter(rclcpp::Parameter("/rpi_led/debug_image/compressed/jpeg_quality", 20));

            this->declare_parameter<std::string>("/rpi_led/debug_image/compressed/format", "jpeg");
            this->set_parameter(rclcpp::Parameter("/rpi_led/debug_image/compressed/format", "jpeg"));

            // Note: due to use of shared_from_this() this cannot be in the constructor
            // to avoid bad_weak_ptr error
            image_transport::ImageTransport it(shared_from_this());
            debugImagePublisher_ = it.advertise("/rpi_led/debug_image", 1);
            debugImageTimer_ = this->create_wall_timer(std::chrono::seconds(1),
                                                       std::bind(&RpiLedTrackingNode::publishDebugImage, this));
        }
    }

    void runTracking()
    {
        auto frameStart = this->now();

        cv::Mat frame;
        if (!video_.read(frame))
        {
            RCLCPP_WARN(this->get_logger(), "Failed to read frame. Skipping frame...");
            return;
        }

        // flip the frame since camera is mounted upside down
        cv::Mat flippedFrame;
        cv::flip(frame, flippedFrame, -1); // Flip both vertically and horizontally (180° rotation)
        auto afterRead = this->now();

        // immediately get timestamp after video read
        auto timestamp = this->now();

        TrackingResult trackingResult = ledMotionEstimator_->update(flippedFrame, imageDebug_);
        auto afterTracking = this->now();
        if (trackingResult.success)
        {
            // message to publish
            ControllerPoseMsg controllerPoseMsg;
            controllerPoseMsg.header.stamp = timestamp;
            controllerPoseMsg.header.frame_id = PUBLISH_FRAME_ID;
            controllerPoseMsg.reprojection_error = trackingResult.reprojectionErr;

            if (trackingResult.reprojectionErr > reprojectionErrorMaximum_)
            {
                RCLCPP_INFO(this->get_logger(), "Rejected estimation with reprojection err: %f",
                            trackingResult.reprojectionErr);

                controllerPoseMsg.success = false;
                posePublisher_->publish(controllerPoseMsg);
            }
            else
            {
                const cv::Mat translation = ledMotionEstimator_->getTranslation();
                const cv::Mat rotation = ledMotionEstimator_->getRotation();

                // Rotation: use Q_oc (object->camera) directly
                Eigen::Quaterniond Q_oc = rvecToQuaternion(rotation);

                // Translation: t_oc as position in camera frame (convert to meters)
                Eigen::Vector3d t_oc(translation.at<double>(0), translation.at<double>(1), translation.at<double>(2));
                const double mm2m = 0.001;
                Eigen::Vector3d t_oc_m = t_oc * mm2m;

                // header data
                std::string frameId = "camera_optical_frame";

                // construct pose message
                geometry_msgs::msg::Pose poseMsg;
                poseMsg.position.x = t_oc_m.x();
                poseMsg.position.y = t_oc_m.y();
                poseMsg.position.z = t_oc_m.z();

                poseMsg.orientation.x = Q_oc.x();
                poseMsg.orientation.y = Q_oc.y();
                poseMsg.orientation.z = Q_oc.z();
                poseMsg.orientation.w = Q_oc.w();

                controllerPoseMsg.pose = poseMsg;

                posePublisher_->publish(controllerPoseMsg);

                RCLCPP_INFO_THROTTLE(this->get_logger(), *(this->get_clock()), 1000,
                                     "Publishing pose estimate with mean reprojection error: %f px",
                                     trackingResult.reprojectionErr);
            }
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

        // === Profiling output ===
        double readMs = (afterRead - frameStart).seconds() * 1000.0;
        double trackingMs = (afterTracking - afterRead).seconds() * 1000.0;
        double totalMs = (afterTracking - frameStart).seconds() * 1000.0;

        // create profiling message
        LedPoseProfilingMsg profilingMsg;
        profilingMsg.header.stamp = timestamp;
        profilingMsg.header.frame_id = PUBLISH_FRAME_ID;
        profilingMsg.read_time_ms = readMs;
        profilingMsg.tracking_time_ms = trackingMs;
        profilingMsg.total_time_ms = totalMs;

        // RCLCPP_INFO_THROTTLE(this->get_logger(), *(this->get_clock()), 1000,
        //                      "Timing: read=%.2f ms, tracking=%.2f ms, total=%.2f ms", readMs, trackingMs, totalMs);

        // === FPS counter ===
        frameCount_++;
        auto now = this->now();
        if (lastFpsTime_.nanoseconds() == 0)
        {
            lastFpsTime_ = now; // initialize first time
        }
        if ((now - lastFpsTime_).seconds() >= 1.0)
        {
            double fps = frameCount_ / (now - lastFpsTime_).seconds();
            // RCLCPP_INFO(this->get_logger(), "Effective FPS: %.2f (frame time avg %.2f ms)", fps, 1000.0 / fps);
            frameCount_ = 0;
            lastFpsTime_ = now;

            profilingMsg.effective_fps = fps;
        }

        profilingPublisher_->publish(profilingMsg);
    }

  private:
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

    while (rclcpp::ok())
    {
        node->runTracking();
        rclcpp::spin_some(node);
    }

    rclcpp::shutdown();
    return 0;
}
