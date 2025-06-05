#include "teleop_tracking/led_motion_estimator.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>

using namespace teleop_tracking;

namespace
{
static const unsigned long MAX_TRACKED_POINTS = 5;
}

LedMotionEstimator::LedMotionEstimator(cv::Scalar hsvLowerBound, cv::Scalar hsvUpperBound)
    : hsvLowerBound_(hsvLowerBound), hsvUpperBound_(hsvUpperBound), estimatedTranslation_(0, 0)
{
    loadIntrinsicMatrix();
}

LedMotionEstimator::LedMotionEstimator(cv::Scalar hsvLowerBound, cv::Scalar hsvUpperBound, float minimumContourArea)
    : hsvLowerBound_(hsvLowerBound), hsvUpperBound_(hsvUpperBound), minimumContourArea_(minimumContourArea),
      estimatedTranslation_(0, 0)
{
    loadIntrinsicMatrix();
}

void LedMotionEstimator::loadIntrinsicMatrix()
{
    std::string packagePath = ament_index_cpp::get_package_share_directory("teleop_tracking");
    std::string calibFilePath = packagePath + "/camera_calibration.yaml";
    cv::FileStorage fs(calibFilePath, cv::FileStorage::READ);

    if (!fs.isOpened())
        throw std::runtime_error("Failed to open calibration file at: " + calibFilePath);

    fs["camera_matrix"] >> intrinsicMatrixK_;
}

LedMotionEstimator::~LedMotionEstimator() { cv::destroyAllWindows(); }

void LedMotionEstimator::updateVideoTracking(const cv::Mat &videoFrame, bool debugVisualizeEnable = false)
{
    // Convert the frame from BGR to HSV color space
    cv::Mat hsvFrame;
    cv::cvtColor(videoFrame, hsvFrame, cv::COLOR_BGR2HSV);

    cv::Mat mask = getBoundsMask(hsvFrame);
    std::vector<Contour> contours = getContours(mask, MAX_TRACKED_POINTS);

    // Lucas-Kanade optical flow
    cv::Mat grayFrame;
    cv::cvtColor(videoFrame, grayFrame, cv::COLOR_BGR2GRAY);
    std::vector<cv::Point2f> centroids = calculateContourCentroids(contours);
    if (!previousLKPoints_.empty())
    {
        std::vector<cv::Point2f> nextPoints;
        std::vector<uchar> status;
        std::vector<float> err;

        cv::calcOpticalFlowPyrLK(prevGrayFrame_, grayFrame, previousLKPoints_, nextPoints, status, err);
        calculateEstimatedTranslation(nextPoints, status);

        if (debugVisualizeEnable)
        {
            drawDetectedContours(contours, videoFrame);
            drawOpticalFlow(videoFrame, centroids, nextPoints, status);
        }
    }
    prevGrayFrame_ = grayFrame.clone();
    previousLKPoints_ = centroids;

    // Show the result
    if (debugVisualizeEnable)
    {
        cv::imshow("Video feed", videoFrame);
        cv::imshow("Mask", mask);
        cv::waitKey(1);
    }
}

cv::Mat LedMotionEstimator::getBoundsMask(const cv::Mat &hsvFrame)
{
    cv::Mat mask;
    cv::inRange(hsvFrame, hsvLowerBound_, hsvUpperBound_, mask);

    // clean the mask
    cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

    return mask;
}

std::vector<Contour> LedMotionEstimator::getContours(const cv::Mat &mask, const unsigned long maximumContourCount)
{
    std::vector<Contour> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    // Sort contours by area in descending order
    std::sort(contours.begin(), contours.end(),
              [](const Contour &a, const Contour &b) { return cv::contourArea(a) > cv::contourArea(b); });

    // Limit to top 5
    if (contours.size() > maximumContourCount)
    {
        contours.resize(maximumContourCount);
    }

    return contours;
}

std::vector<cv::Point2f> LedMotionEstimator::calculateContourCentroids(std::vector<Contour> contours)
{
    std::vector<cv::Point2f> currentPoints;
    for (const auto &contour : contours)
    {
        double area = cv::contourArea(contour);
        if (area > minimumContourArea_)
        {
            cv::Moments m = cv::moments(contour);
            if (m.m00 != 0)
            {
                cv::Point2f centroid(m.m10 / m.m00, m.m01 / m.m00);
                currentPoints.push_back(centroid);
            }
        }
    }

    return currentPoints;
}

void LedMotionEstimator::drawDetectedContours(std::vector<Contour> &contours, cv::Mat videoFrame)
{
    for (size_t i = 0; i < contours.size(); i++)
    {
        double area = cv::contourArea(contours[i]);
        if (area > minimumContourArea_)
        {
            cv::Point2f center;
            float radius;
            cv::minEnclosingCircle(contours[i], center, radius);
            cv::circle(videoFrame, center, static_cast<int>(radius), cv::Scalar(0, 255, 0), 2);
        }
    }
}

void LedMotionEstimator::calculateEstimatedTranslation(const std::vector<cv::Point2f> &nextPoints,
                                                       const std::vector<uchar> &status)
{
    cv::Point2f totalTranslation(0, 0);
    int count = 0;

    for (size_t i = 0; i < nextPoints.size(); ++i)
    {
        if (status[i])
        {
            cv::Point2f delta = nextPoints[i] - previousLKPoints_[i];
            totalTranslation += delta;
            count++;
        }
    }

    if (count > 0)
    {
        // for now, use average translation
        estimatedTranslation_ = totalTranslation * (1.0f / count);
    }
}

void LedMotionEstimator::drawOpticalFlow(const cv::Mat &videoFrame, const std::vector<cv::Point2f> &centroids,
                                         const std::vector<cv::Point2f> &nextPoints, const std::vector<uchar> &status)
{
    // draw centroids of contours
    for (const auto &centroid : centroids)
    {
        cv::circle(videoFrame, centroid, 3, cv::Scalar(255, 0, 0), -1);
    }

    // draw optical flow
    for (size_t i = 0; i < nextPoints.size(); ++i)
    {
        if (status[i])
        {
            cv::arrowedLine(videoFrame, previousLKPoints_[i], nextPoints[i], cv::Scalar(0, 0, 255), 2);
        }
    }
}

cv::Point2f LedMotionEstimator::getEstimatedTranslation() { return estimatedTranslation_; }
