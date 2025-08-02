#pragma once

#include <opencv2/core/mat.hpp>
#include <rclcpp/logger.hpp>

namespace teleop_tracking
{

struct TrackingResult
{
    bool success = false;
    double reprojectionErr = 0;
};

struct LedMotionEstimatorConfig
{
    cv::Scalar hsvLowerBound{};
    cv::Scalar hsvUpperBound{};
    float minimumContourArea = 0.0f;
    std::vector<cv::Point3f> ledCoords{};
    std::string calibrationParametersPath{};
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
};

} // namespace teleop_tracking
