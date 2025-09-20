#include "ament_index_cpp/get_package_share_directory.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "teleop_messages/msg/controller_pose.hpp"
#include "teleop_messages/msg/faessler_profiling.hpp"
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
#include <motion_estimation/faessler_motion_estimator.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>

namespace
{
static const std::string NODE_NAME = "rpi_led_node";
// static const std::string VIDEO_PIPELINE =
//     "libcamerasrc ! video/x-raw,format=BGR,width=640,height=480,framerate=5892/100 ! appsink";
static const std::string VIDEO_PIPELINE =
    "libcamerasrc ! video/x-raw,format=BGR,width=1280,height=960,framerate=43/1 ! appsink";

const std::string PUBLISH_FRAME_ID = "camera_optical_frame";
const std::string LED_PROFILING_TOPIC_NAME = "/rpi_led/profiling";
const std::string FAESSLER_PROFILING_TOPIC_NAME = "/rpi_faessler/profiling";

}; // namespace

namespace teleop_tracking
{
using ControllerPoseMsg = teleop_messages::msg::ControllerPose;
using LedPoseProfilingMsg = teleop_messages::msg::LedPoseProfiling;
using FaesslerProfilingMsg = teleop_messages::msg::FaesslerProfiling;

class RpiLedTrackingNode : public rclcpp::Node
{
  private:
    rclcpp::Publisher<ControllerPoseMsg>::SharedPtr posePublisher_;
    rclcpp::Publisher<LedPoseProfilingMsg>::SharedPtr ledProfilingPublisher_;
    rclcpp::Publisher<FaesslerProfilingMsg>::SharedPtr faesslerProfilingPublisher_;
    image_transport::Publisher debugImagePublisher_;
    std::unique_ptr<FaesslerLedMotionEstimator> faesslerMotionEstimator_;
    rclcpp::TimerBase::SharedPtr videoUpdateTimer_;
    rclcpp::TimerBase::SharedPtr debugImageTimer_;
    cv::VideoCapture video_;
    cv::Mat debugFrame_;
    bool imageDebug_;
    double reprojectionErrorMaximum_;
    long frameCount_ = 0;
    rclcpp::Time lastFpsTime_;
    double lastEffectiveFps_ = 0;

  public:
    RpiLedTrackingNode() : Node(NODE_NAME)
    {
        // params
        this->declare_parameter<std::string>("led_tracker", "base"); // default is "base"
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

        faesslerMotionEstimator_ = std::make_unique<FaesslerLedMotionEstimator>(config, this->get_logger());

        // define publishers
        posePublisher_ = this->create_publisher<ControllerPoseMsg>("/rpi_led/pose", rclcpp::SensorDataQoS());
        ledProfilingPublisher_ = this->create_publisher<LedPoseProfilingMsg>(LED_PROFILING_TOPIC_NAME, 10);
        faesslerProfilingPublisher_ = this->create_publisher<FaesslerProfilingMsg>(FAESSLER_PROFILING_TOPIC_NAME, 10);

        RCLCPP_INFO(this->get_logger(), "TeleopTrackingNode successfully initialized.");

        video_.open(VIDEO_PIPELINE, cv::CAP_GSTREAMER);
        if (!video_.isOpened())
        {
            throw std::runtime_error("Failed to open video pipeline!");
            rclcpp::shutdown();
        }
        RCLCPP_INFO(this->get_logger(), "Video pipeline: %s", VIDEO_PIPELINE.c_str());

        RCLCPP_INFO(this->get_logger(), "Waiting for first video frame...");
    }

    void initialize()
    {
        // Timer for publishing what the camera sees once a second
        if (imageDebug_)
        {
            // Configure compression parameters
            this->declare_parameter<int>("rpi_led.debug_image.compressed.jpeg_quality", 95);
            this->set_parameter(rclcpp::Parameter("rpi_led.debug_image.compressed.jpeg_quality", 50));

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

        TrackingResult trackingResult = faesslerMotionEstimator_->update(flippedFrame, imageDebug_);
        const auto faesslerProfiling = faesslerMotionEstimator_->getProfilingMetrics();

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
                const cv::Mat translation = faesslerMotionEstimator_->getTranslation();
                const cv::Mat rotation = faesslerMotionEstimator_->getRotation();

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

        // === LED Profiling output ===
        double readMs = (afterRead - frameStart).seconds() * 1000.0;
        double trackingMs = (afterTracking - afterRead).seconds() * 1000.0;
        double totalMs = (afterTracking - frameStart).seconds() * 1000.0;

        // create LED profiling message
        LedPoseProfilingMsg ledProfilingMsg;
        ledProfilingMsg.header.stamp = timestamp;
        ledProfilingMsg.header.frame_id = PUBLISH_FRAME_ID;
        ledProfilingMsg.read_time_ms = readMs;
        ledProfilingMsg.tracking_time_ms = trackingMs;
        ledProfilingMsg.total_time_ms = totalMs;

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
            frameCount_ = 0;
            lastFpsTime_ = now;

            ledProfilingMsg.effective_fps = fps;
            lastEffectiveFps_ = fps;
        }
        else
        {
            ledProfilingMsg.effective_fps = lastEffectiveFps_;
        }

        ledProfilingPublisher_->publish(ledProfilingMsg);

        // === Faessler profiling output ===
        FaesslerProfilingMsg faesslerProfilingMsg;

        // Durations in ms
        // // Durations in ms
        faesslerProfilingMsg.mask_processing_ms =
            safeDurationMs(faesslerProfiling.maskProcessingTime, faesslerProfiling.startUpdateTime);
        RCLCPP_INFO(this->get_logger(), "1");

        faesslerProfilingMsg.contours_ms =
            safeDurationMs(faesslerProfiling.getContoursTime, faesslerProfiling.maskProcessingTime);
        RCLCPP_INFO(this->get_logger(), "2");

        faesslerProfilingMsg.centroids_ms =
            safeDurationMs(faesslerProfiling.getCentroidsTime, faesslerProfiling.getContoursTime);
        RCLCPP_INFO(this->get_logger(), "3 getCentroidsTime clock type = %d, getContoursTime clock type = %d",
                    faesslerProfiling.getCentroidsTime ? faesslerProfiling.getCentroidsTime->get_clock_type() : -1,
                    faesslerProfiling.getContoursTime ? faesslerProfiling.getContoursTime->get_clock_type() : -1);

        faesslerProfilingMsg.correspondences_lk_ms =
            safeDurationMs(faesslerProfiling.getCorrespondencesLKTime, faesslerProfiling.getCentroidsTime);
        RCLCPP_INFO(this->get_logger(), "4 getCorrespondencesLKTime clock type = %d, getCentroidsTime clock type = %d",
                    faesslerProfiling.getCorrespondencesLKTime
                        ? faesslerProfiling.getCorrespondencesLKTime->get_clock_type()
                        : -1,
                    faesslerProfiling.getCentroidsTime ? faesslerProfiling.getCentroidsTime->get_clock_type() : -1);

        faesslerProfilingMsg.brute_force_correspondence_ms =
            safeDurationMs(faesslerProfiling.getBruteForceCorrespondenceTime, faesslerProfiling.getCentroidsTime);
        RCLCPP_INFO(this->get_logger(), "5");

        faesslerProfilingMsg.solve_pnp_ms =
            safeDurationMs(faesslerProfiling.solvePnpTime, faesslerProfiling.getBruteForceCorrespondenceTime);
        RCLCPP_INFO(this->get_logger(), "6");

        faesslerProfilingMsg.total_update_ms =
            safeDurationMs(faesslerProfiling.endUpdateTime, faesslerProfiling.startUpdateTime);
        RCLCPP_INFO(this->get_logger(), "7");

        // Flags
        faesslerProfilingMsg.use_roi = faesslerProfiling.useROI;
        faesslerProfilingMsg.use_lk = faesslerProfiling.useLK;
        faesslerProfilingMsg.use_faessler_corr = faesslerProfiling.useFaesslerCorr;

        // Counters
        faesslerProfilingMsg.detections_this_update = static_cast<uint32_t>(faesslerProfiling.detectionsThisUpdate);

        faesslerProfilingPublisher_->publish(faesslerProfilingMsg);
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

    inline float safeDurationMs(const std::optional<rclcpp::Time> &end, const std::optional<rclcpp::Time> &start)
    {
        if (end.has_value() && start.has_value() && end->get_clock_type() == start->get_clock_type())
        {
            return static_cast<float>((*end - *start).seconds() * 1000.0);
        }
        return 0.0f; // default if unset or mismatched
    }

}; // namespace teleop_tracking
}; // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<teleop_tracking::RpiLedTrackingNode>();
    node->initialize();

    // run with while loop instead of spin.
    // this ensures the loop goes as fast
    // as it can.
    while (rclcpp::ok())
    {
        node->runTracking();
        rclcpp::spin_some(node);
    }

    rclcpp::shutdown();
    return 0;
}
