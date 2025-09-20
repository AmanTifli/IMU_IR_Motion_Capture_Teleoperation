#pragma once

#include <opencv2/core/mat.hpp>
#include <optional>
#include <rclcpp/logger.hpp>
#include <rclcpp/time.hpp>

namespace teleop_tracking
{

struct TrackingResult
{
    bool success = false;
    double reprojectionErr = 0;
    std::optional<cv::Mat> debugVideoFrame = std::nullopt;
    std::optional<cv::Mat> debugMaskFrame = std::nullopt;
};

struct LedMotionEstimatorConfig
{
    cv::Scalar hsvLowerBound{};
    cv::Scalar hsvUpperBound{};
    float minimumContourArea = 0.0f;
    std::vector<cv::Point3f> ledCoords{};
    std::string calibrationParametersPath{};
};

struct ProfilingMetrics
{
    rclcpp::Time startUpdateTime;
    rclcpp::Time maskProcessingTime;
    rclcpp::Time getContoursTime;
    rclcpp::Time getCentroidsTime;
    rclcpp::Time getCorrespondencesLKTime;
    rclcpp::Time getBruteForceCorrespondenceTime;
    rclcpp::Time solvePnpTime;
    rclcpp::Time endUpdateTime;
    bool useROI = false;
    bool useLK = false;
    bool useFaesslerCorr = false;
    size_t detectionsThisUpdate = 0;
};

class ILedMotionEstimator
{
  public:
    virtual ~ILedMotionEstimator() = default;

    virtual TrackingResult update(const cv::Mat &videoFrame, bool debugVisualizeEnable) = 0;

    virtual const cv::Mat &getTranslation() const = 0;
    virtual const cv::Mat &getRotation() const = 0;
    virtual const cv::Mat &getTranslationDelta() const = 0;
    virtual const cv::Mat &getRotationDelta() const = 0;
    virtual const ProfilingMetrics &getProfilingMetrics() const = 0;
};

} // namespace teleop_tracking
