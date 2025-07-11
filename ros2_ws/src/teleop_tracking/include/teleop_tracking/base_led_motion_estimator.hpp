#pragma once
#include "led_motion_estimator_interface.hpp"
#include <opencv2/core/types.hpp>
#include <opencv2/opencv.hpp>
#include <optional>
#include <rclcpp/logger.hpp>

using Contour = std::vector<cv::Point>;

namespace teleop_tracking
{
class BaseLedMotionEstimator : public ILedMotionEstimator
{
  private:
    // Lucas Kanade variables
    cv::Mat prevGrayFrame_;
    std::vector<cv::Point2f> previousLKPoints_;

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

    // pose estimation
    cv::Mat translation_ = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat rotation_ = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat translationDelta_;
    cv::Mat rotationDelta_;

    // logging
    const rclcpp::Logger logger_;

  public:
    BaseLedMotionEstimator(cv::Scalar hsvUpperBound, cv::Scalar hsvLowerBound, rclcpp::Logger logger);
    BaseLedMotionEstimator(cv::Scalar hsvUpperBound, cv::Scalar hsvLowerBound, float minimumContourArea,
                           rclcpp::Logger logger);
    ~BaseLedMotionEstimator();
    TrackingResult updateVideoTracking(const cv::Mat &videoFrame, bool debugVisualizeEnable) override;
    const cv::Mat &getTranslation() const override;
    const cv::Mat &getRotation() const override;
    const cv::Mat &getTranslationDelta() const override;
    const cv::Mat &getRotationDelta() const override;

  private:
    void loadCalibrationMatrices();
    cv::Mat getBoundsMask(const cv::Mat &hsvFrame);
    std::vector<Contour> getContours(const cv::Mat &mask, const unsigned long maximumContourCount);
    std::vector<cv::Point2f> calculateContourCentroids(std::vector<Contour> contours);
    double calculateReprojectionError(const cv::Mat &rvec, const cv::Mat &tvec,
                                      const std::vector<cv::Point2f> &centroids) const;

    /**
     * @brief Sorts the given vector of 2D centroids in-place to match the order of known 3D objectPoints
     *        for use with cv::solvePnP. The assumed layout is a wedge-shaped LED pattern:
     *        - One top LED (highest point, smallest y)
     *        - Two middle LEDs (next lowest y values, sorted left to right by x)
     *        - Two bottom LEDs (largest y values, also sorted left to right by x)
     *
     * This ordering ensures correct 2D-3D point correspondences for pose estimation.
     *
     * @param centroids A vector of exactly 5 detected 2D points (e.g., from blob centroids).
     */
    void sortCentroids(std::vector<cv::Point2f> &centroids);

    void drawDetectedContours(std::vector<Contour> &contours, cv::Mat videoFrame);
    void drawOpticalFlow(const cv::Mat &videoFrame, const std::vector<cv::Point2f> &centroids,
                         const std::vector<cv::Point2f> &nextPoints, const std::vector<uchar> &status);
};
} // namespace teleop_tracking
