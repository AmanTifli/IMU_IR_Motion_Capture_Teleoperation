#include "ament_index_cpp/get_package_share_directory.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <Eigen/Dense>
#include <cmath>
#include <fstream>
#include <iostream>
#include <opencv2/aruco.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>

namespace teleop_tracking
{

class ArucoPoseNode : public rclcpp::Node
{
  public:
    ArucoPoseNode() : Node("aruco_pose_node")
    {
        // Parameters
        imageDebug_ = this->declare_parameter<bool>("image_debug", true);
        markerLength_ = this->declare_parameter<double>("marker_length", 0.02); // 2 cm default
        cameraIndex_ = this->declare_parameter<int>("camera_index", 0);

        // Load calibration
        std::string packagePath = ament_index_cpp::get_package_share_directory("desktop_teleop_nodes");
        std::string calibFilePath = packagePath + "/webcam_camera_calibration.yaml";
        loadCalibration(calibFilePath);

        // Setup camera
        cap_.open(cameraIndex_);
        if (!cap_.isOpened())
        {
            throw std::runtime_error("Failed to open webcam!");
        }

        RCLCPP_INFO(this->get_logger(), "Using calibration: %s", calibFilePath.c_str());
        RCLCPP_INFO(this->get_logger(), "Initialized webcam on index %d", cameraIndex_);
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
                // Draw red outline and axis
                cv::aruco::drawDetectedMarkers(frame, corners, ids, cv::Scalar(0, 0, 255));
                cv::drawFrameAxes(frame, cameraMatrix_, distCoeffs_, rvecs[i], tvecs[i], markerLength_ * 0.5f);

                // --- Compute pose ---
                Eigen::Vector3d t(tvecs[i][0], tvecs[i][1], tvecs[i][2]);

                cv::Mat R_cv;
                cv::Rodrigues(rvecs[i], R_cv);
                Eigen::Matrix3d R;
                cv::cv2eigen(R_cv, R);

                // --- Convert to roll, pitch, yaw (in degrees) ---
                Eigen::Vector3d euler = R.eulerAngles(2, 1, 0); // returns [yaw, pitch, roll] in radians
                double roll = euler[2] * 180.0 / M_PI;
                double pitch = euler[1] * 180.0 / M_PI;
                double yaw = euler[0] * 180.0 / M_PI;

                // Print result
                RCLCPP_INFO(this->get_logger(),
                            "Marker %d: Position [%.3f, %.3f, %.3f] m | Roll %.1f°, Pitch %.1f°, Yaw %.1f°", ids[i],
                            t.x(), t.y(), t.z(), roll, pitch, yaw);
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
    cv::Ptr<cv::aruco::Dictionary> dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);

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
