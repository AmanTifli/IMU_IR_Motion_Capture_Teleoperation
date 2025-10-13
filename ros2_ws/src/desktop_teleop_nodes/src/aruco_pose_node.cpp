#include "ament_index_cpp/get_package_share_directory.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <Eigen/Dense>
#include <cmath>
#include <fstream>
#include <iostream>
#include <mutex>
#include <numeric>
#include <opencv2/aruco.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>

namespace teleop_tracking
{

class ArucoPoseNode : public rclcpp::Node
{
  public:
    ArucoPoseNode() : Node("aruco_pose_node"), running_(true)
    {
        // Parameters
        imageDebug_ = this->declare_parameter<bool>("image_debug", true);
        markerLength_ = this->declare_parameter<double>("marker_length", 0.02);
        cameraIndex_ = this->declare_parameter<int>("camera_index", 0);

        // Load calibration
        std::string packagePath = ament_index_cpp::get_package_share_directory("desktop_teleop_nodes");
        std::string calibFilePath = packagePath + "/webcam_camera_calibration.yaml";
        loadCalibration(calibFilePath);

        // Camera
        cap_.open(cameraIndex_);
        if (!cap_.isOpened())
        {
            throw std::runtime_error("Failed to open webcam!");
        }

        RCLCPP_INFO(this->get_logger(), "Using calibration: %s", calibFilePath.c_str());
        RCLCPP_INFO(this->get_logger(), "Initialized webcam on index %d", cameraIndex_);

        // Services
        resetSrv_ = this->create_service<std_srvs::srv::Trigger>(
            "aruco_reset", std::bind(&ArucoPoseNode::handleReset, this, std::placeholders::_1, std::placeholders::_2));

        stopSrv_ = this->create_service<std_srvs::srv::Trigger>(
            "aruco_stop", std::bind(&ArucoPoseNode::handleStop, this, std::placeholders::_1, std::placeholders::_2));
    }

    void run()
    {
        cv::Mat frame;
        if (!cap_.read(frame))
        {
            RCLCPP_WARN(this->get_logger(), "Failed to read frame.");
            return;
        }

        // Detect ArUco markers
        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;
        cv::aruco::detectMarkers(frame, dictionary_, corners, ids);

        if (!ids.empty())
        {
            std::vector<cv::Vec3d> rvecs, tvecs;
            cv::aruco::estimatePoseSingleMarkers(corners, markerLength_, cameraMatrix_, distCoeffs_, rvecs, tvecs);

            for (size_t i = 0; i < ids.size(); ++i)
            {
                cv::aruco::drawDetectedMarkers(frame, corners, ids, cv::Scalar(0, 0, 255));
                cv::drawFrameAxes(frame, cameraMatrix_, distCoeffs_, rvecs[i], tvecs[i], markerLength_ * 0.5f);

                // Pose
                Eigen::Vector3d t(tvecs[i][0], tvecs[i][1], tvecs[i][2]);
                cv::Mat R_cv;
                cv::Rodrigues(rvecs[i], R_cv);
                Eigen::Matrix3d R;
                cv::cv2eigen(R_cv, R);

                Eigen::Vector3d euler = R.eulerAngles(2, 1, 0); // yaw, pitch, roll
                double roll = euler[2] * 180.0 / M_PI;
                double pitch = euler[1] * 180.0 / M_PI;
                double yaw = euler[0] * 180.0 / M_PI;

                if (running_)
                {
                    std::lock_guard<std::mutex> lock(dataMutex_);
                    x_.push_back(t.x());
                    y_.push_back(t.y());
                    z_.push_back(t.z());
                    roll_.push_back(roll);
                    pitch_.push_back(pitch);
                    yaw_.push_back(yaw);

                    auto [avg, stddev] = computeStats();

                    RCLCPP_INFO(this->get_logger(), "Marker %d: Pos [%.3f, %.3f, %.3f] m | RPY [%.3f°, %.3f°, %.3f°]",
                                ids[i], t.x(), t.y(), t.z(), roll, pitch, yaw);

                    RCLCPP_INFO(this->get_logger(),
                                "Running Avg [X %.3f±%.3f, Y %.3f±%.3f, Z %.3f±%.3f, "
                                "R %.3f°±%.3f°, P %.3f°±%.3f°, Y %.3f°±%.3f°]",
                                avg[0], stddev[0], avg[1], stddev[1], avg[2], stddev[2], avg[3], stddev[3], avg[4],
                                stddev[4], avg[5], stddev[5]);
                }
            }
        }

        if (imageDebug_)
        {
            cv::imshow("Aruco Pose Debug", frame);
            cv::waitKey(1);
        }
    }

  private:
    cv::VideoCapture cap_;
    cv::Mat cameraMatrix_, distCoeffs_;
    bool imageDebug_;
    double markerLength_;
    int cameraIndex_;
    bool running_ = false;

    cv::Ptr<cv::aruco::Dictionary> dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);

    std::vector<double> x_, y_, z_, roll_, pitch_, yaw_;
    std::mutex dataMutex_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetSrv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stopSrv_;

    void loadCalibration(const std::string &path)
    {
        cv::FileStorage fs(path, cv::FileStorage::READ);
        if (!fs.isOpened())
        {
            throw std::runtime_error("Failed to open calibration file: " + path);
        }

        fs["camera_matrix"] >> cameraMatrix_;
        fs["distortion_coefficients"] >> distCoeffs_;
        if (cameraMatrix_.empty() || distCoeffs_.empty())
        {
            throw std::runtime_error("Invalid calibration file format!");
        }
        fs.release();
    }

    std::pair<std::array<double, 6>, std::array<double, 6>> computeStats()
    {
        // std::lock_guard<std::mutex> lock(dataMutex_);
        std::array<double, 6> avg = {0}, stddev = {0};
        const size_t n = x_.size();
        if (n == 0)
            return {avg, stddev};

        auto meanStd = [](const std::vector<double> &v)
        {
            double mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
            double var = 0.0;
            for (double val : v)
                var += (val - mean) * (val - mean);
            var /= v.size();
            return std::pair<double, double>{mean, std::sqrt(var)};
        };

        std::tie(avg[0], stddev[0]) = meanStd(x_);
        std::tie(avg[1], stddev[1]) = meanStd(y_);
        std::tie(avg[2], stddev[2]) = meanStd(z_);
        std::tie(avg[3], stddev[3]) = meanStd(roll_);
        std::tie(avg[4], stddev[4]) = meanStd(pitch_);
        std::tie(avg[5], stddev[5]) = meanStd(yaw_);

        return {avg, stddev};
    }

    // --- Trigger service callbacks ---
    void handleReset(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {
        std::lock_guard<std::mutex> lock(dataMutex_);
        x_.clear();
        y_.clear();
        z_.clear();
        roll_.clear();
        pitch_.clear();
        yaw_.clear();

        resp->success = true;
        resp->message = "Aruco running averages reset.";
        running_ = true;
        RCLCPP_INFO(this->get_logger(), "%s", resp->message.c_str());
    }

    void handleStop(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                    std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {
        running_ = false;
        resp->success = true;
        resp->message = "Aruco tracking stopped (averages frozen).";
        RCLCPP_INFO(this->get_logger(), "%s", resp->message.c_str());
    }
};

} // namespace teleop_tracking

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<teleop_tracking::ArucoPoseNode>();

    while (rclcpp::ok())
    {
        node->run();
        rclcpp::spin_some(node);
    }

    rclcpp::shutdown();
    return 0;
}
