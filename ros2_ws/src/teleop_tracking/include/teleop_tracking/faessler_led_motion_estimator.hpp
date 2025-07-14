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
    std::array<cv::Point3f, 3> combination;
    std::vector<cv::Point3f> unused;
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

    /**
     * Returns all elements in vec that are not present in arr.
     *
     * This performs a one-way difference: it filters out any values in vec
     * that also appear in arr.
     *
     * Used for finding unused LEDs and detections
     */
    template <typename T>
    std::vector<T> getCollectionDifference(const std::vector<T> &vec, const std::array<T, 3> &arr) const
    {
        std::vector<T> result;

        for (const auto &value : vec)
            if (std::find(arr.begin(), arr.end(), value) == arr.end())
                result.push_back(value);

        return result;
    }
};
} // namespace teleop_tracking
