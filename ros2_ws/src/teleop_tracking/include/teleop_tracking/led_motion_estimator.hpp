#pragma once
#include <opencv2/core/types.hpp>
#include <opencv2/opencv.hpp>

using Contour = std::vector<cv::Point>;

namespace teleop_tracking
{
class LedMotionEstimator
{
  private:
    // Lucas Kanade variables
    cv::Mat prevGrayFrame_;
    std::vector<cv::Point2f> previousLKPoints_;

    // detection variables
    cv::Scalar hsvLowerBound_;
    cv::Scalar hsvUpperBound_;
    float minimumContourArea_;
    cv::Point2f estimatedTranslation_;
    cv::Mat intrinsicMatrixK_;

  public:
    LedMotionEstimator(cv::Scalar hsvUpperBound, cv::Scalar hsvLowerBound);
    LedMotionEstimator(cv::Scalar hsvUpperBound, cv::Scalar hsvLowerBound, float minimumContourArea);
    ~LedMotionEstimator();
    void updateVideoTracking(const cv::Mat &videoFrame, bool debugVisualizeEnable);
    cv::Point2f getEstimatedTranslation();

  private:
    void loadIntrinsicMatrix();
    cv::Mat getBoundsMask(const cv::Mat &hsvFrame);
    std::vector<Contour> getContours(const cv::Mat &mask, const unsigned long maximumContourCount);
    std::vector<cv::Point2f> calculateContourCentroids(std::vector<Contour> contours);
    void drawDetectedContours(std::vector<Contour> &contours, cv::Mat videoFrame);
    void drawOpticalFlow(const cv::Mat &videoFrame, const std::vector<cv::Point2f> &centroids,
                         const std::vector<cv::Point2f> &nextPoints, const std::vector<uchar> &status);
    void calculateEstimatedTranslation(const std::vector<cv::Point2f> &nextPoints, const std::vector<uchar> &status);
};
} // namespace teleop_tracking
