#pragma once
#include "led_motion_estimator_interface.hpp"
#include <cstddef>
#include <opencv2/core/types.hpp>
#include <opencv2/opencv.hpp>
#include <optional>
#include <rclcpp/logger.hpp>

using Contour = std::vector<cv::Point>;

struct Led3dCombo
{
    std::array<std::size_t, 3> combination;
    std::vector<std::size_t> unused;
};

struct CorrespondanceResult
{
    std::vector<cv::Point3f> objectPoints;
    std::vector<cv::Point2f> imagePoints;
};

namespace teleop_tracking
{
class FaesslerLedMotionEstimator : public ILedMotionEstimator
{
  private:
    // detection variables
    cv::Scalar hsvLowerBound_;
    cv::Scalar hsvUpperBound_;
    float minimumContourArea_;
    cv::Mat intrinsicMatrixK_;
    cv::Mat distortionMatrix_;
    std::vector<cv::Point3f> objectPoints_ = {
        {0.0f, 0.0f, -5.0f},   // top LED
        {-20.0f, 20.0f, 0.0f}, // middle row left LED
        {20.0f, 20.0f, 0.0f},  // middle row right LED
        {-30.0f, 40.0f, 0.0f}, // bottom row left LED
        {30.0f, 40.0f, 0.0f},  // bottom row right LED
    }; // coordinates in mm
    std::vector<Led3dCombo> ledPositionPermutations_;

    // faessler paper
    const float CORRESPONDANCE_THRESHOLD = 10.0f;
    const float SQUARED_CORRESPONDANCE_THRESHOLD = CORRESPONDANCE_THRESHOLD * CORRESPONDANCE_THRESHOLD;

    // Lucas Kanade variables
    cv::Mat prevGrayFrame_;
    std::vector<cv::Point2f> previousLKPoints_;

    // pose estimation
    cv::Mat translation_ = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat rotation_ = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat translationDelta_;
    cv::Mat rotationDelta_;

    // logging
    const rclcpp::Logger logger_;

  public:
    FaesslerLedMotionEstimator(cv::Scalar hsvUpperBound, cv::Scalar hsvLowerBound, rclcpp::Logger logger);
    FaesslerLedMotionEstimator(cv::Scalar hsvUpperBound, cv::Scalar hsvLowerBound, float minimumContourArea,
                               rclcpp::Logger logger);
    ~FaesslerLedMotionEstimator();
    TrackingResult updateVideoTracking(const cv::Mat &videoFrame, bool debugVisualizeEnable) override;
    const cv::Mat &getTranslation() const override;
    const cv::Mat &getRotation() const override;
    const cv::Mat &getTranslationDelta() const override;
    const cv::Mat &getRotationDelta() const override;

  private:
    void loadCalibrationMatrices();
    void initialize();
    cv::Mat getBoundsMask(const cv::Mat &hsvFrame);
    std::vector<Contour> getContours(const cv::Mat &mask, const unsigned long maximumContourCount);
    std::vector<cv::Point2f> calculateContourCentroids(std::vector<Contour> contours);
    double calculateReprojectionError(const cv::Mat &rvec, const cv::Mat &tvec,
                                      const std::vector<cv::Point2f> &centroids) const;

    void drawDetectedContours(std::vector<Contour> &contours, cv::Mat videoFrame);
    void drawOpticalFlow(const cv::Mat &videoFrame, const std::vector<cv::Point2f> &centroids,
                         const std::vector<cv::Point2f> &nextPoints, const std::vector<uchar> &status);

    CorrespondanceResult determineCorrespondences(const std::vector<cv::Point2f> &detections) const;
    std::vector<std::size_t> getMissingIndices(std::array<std::size_t, 3> usedIndices, size_t N) const;
};
} // namespace teleop_tracking
