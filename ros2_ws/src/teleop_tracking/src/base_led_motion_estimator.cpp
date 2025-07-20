#include "teleop_tracking/base_led_motion_estimator.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

using namespace teleop_tracking;

namespace
{
static const unsigned long MAX_TRACKED_POINTS = 5;
}

BaseLedMotionEstimator::BaseLedMotionEstimator(cv::Scalar hsvLowerBound, cv::Scalar hsvUpperBound,
                                               rclcpp::Logger logger)
    : hsvLowerBound_(hsvLowerBound), hsvUpperBound_(hsvUpperBound), logger_(logger)
{
    loadCalibrationMatrices();
}

BaseLedMotionEstimator::BaseLedMotionEstimator(cv::Scalar hsvLowerBound, cv::Scalar hsvUpperBound,
                                               float minimumContourArea, rclcpp::Logger logger)
    : hsvLowerBound_(hsvLowerBound), hsvUpperBound_(hsvUpperBound), minimumContourArea_(minimumContourArea),
      logger_(logger)
{
    loadCalibrationMatrices();
}

void BaseLedMotionEstimator::loadCalibrationMatrices()
{
    std::string packagePath = ament_index_cpp::get_package_share_directory("teleop_tracking");
    std::string calibFilePath = packagePath + "/camera_calibration.yaml";
    cv::FileStorage fs(calibFilePath, cv::FileStorage::READ);

    if (!fs.isOpened())
        throw std::runtime_error("Failed to open calibration file at: " + calibFilePath);

    fs["camera_matrix"] >> intrinsicMatrixK_;
    fs["distortion_coefficients"] >> distortionMatrix_;
}

BaseLedMotionEstimator::~BaseLedMotionEstimator() { cv::destroyAllWindows(); }

TrackingResult BaseLedMotionEstimator::updateVideoTracking(const cv::Mat &videoFrame, bool debugVisualizeEnable = false)
{
    // return value struct
    TrackingResult result;

    // Convert the frame from BGR to HSV color space
    cv::Mat hsvFrame;
    cv::cvtColor(videoFrame, hsvFrame, cv::COLOR_BGR2HSV);

    cv::Mat mask = getBoundsMask(hsvFrame);
    std::vector<Contour> contours = getContours(mask, MAX_TRACKED_POINTS);

    // carry out solvePnP
    if (contours.size() == 5)
    {
        std::vector<cv::Point2f> centroids = calculateContourCentroids(contours);
        sortCentroids(centroids);

        cv::Mat rvec, tvec;
        bool pnpSuccess = cv::solvePnPRansac(objectPoints_, centroids, intrinsicMatrixK_, distortionMatrix_, rvec, tvec,
                                             false, cv::SOLVEPNP_EPNP);

        if (pnpSuccess)
        {
            double reprojectionErr = calculateReprojectionError(rvec, tvec, centroids);
            RCLCPP_INFO(logger_, "Reprojection error: %f", reprojectionErr);

            translationDelta_ = translation_ - tvec;
            rotationDelta_ = rotation_ - rvec;

            translation_ = tvec.clone();
            rotation_ = rvec.clone();

            result.success = true;
            result.reprojectionErr = reprojectionErr;
        }

        // visual debugging information
        if (debugVisualizeEnable)
        {
            std::vector<cv::Point3f> axes = {
                {20, 0, 0}, // X axis (red)
                {0, 20, 0}, // Y axis (green)
                {0, 0, 20}  // Z axis (blue)
            };

            std::vector<cv::Point2f> imagePoints;
            cv::projectPoints(axes, rvec, tvec, intrinsicMatrixK_, distortionMatrix_, imagePoints);

            cv::line(videoFrame, centroids[0], imagePoints[0], cv::Scalar(0, 0, 255), 2); // X
            cv::line(videoFrame, centroids[0], imagePoints[1], cv::Scalar(0, 255, 0), 2); // Y
            cv::line(videoFrame, centroids[0], imagePoints[2], cv::Scalar(255, 0, 0), 2); // Z
        }
    }

    // Lucas-Kanade optical flow
    // cv::Mat grayFrame;
    // cv::cvtColor(videoFrame, grayFrame, cv::COLOR_BGR2GRAY);
    // std::vector<cv::Point2f> centroids = calculateContourCentroids(contours);
    // if (!previousLKPoints_.empty())
    // {
    //     std::vector<cv::Point2f> nextPoints;
    //     std::vector<uchar> status;
    //     std::vector<float> err;
    //
    //     cv::calcOpticalFlowPyrLK(prevGrayFrame_, grayFrame, previousLKPoints_, nextPoints, status, err);
    //     calculateEstimatedTranslation(nextPoints, status);
    //
    //     if (debugVisualizeEnable)
    //     {
    //         drawDetectedContours(contours, videoFrame);
    //         drawOpticalFlow(videoFrame, centroids, nextPoints, status);
    //     }
    // }
    // prevGrayFrame_ = grayFrame.clone();
    // previousLKPoints_ = centroids;

    // Show the result
    if (debugVisualizeEnable)
    {
        drawDetectedContours(contours, videoFrame);
        cv::imshow("Mask", mask);
        cv::imshow("Video feed", videoFrame);
        cv::waitKey(1);
    }

    return result;
}

double BaseLedMotionEstimator::calculateReprojectionError(const cv::Mat &rvec, const cv::Mat &tvec,
                                                          const std::vector<cv::Point2f> &centroids) const
{
    std::vector<cv::Point2f> projectedPoints;
    cv::projectPoints(objectPoints_, rvec, tvec, intrinsicMatrixK_, distortionMatrix_, projectedPoints);

    double totalError = 0.0;
    for (size_t i = 0; i < centroids.size(); i++)
    {
        // euclidean distance
        double err = cv::norm(centroids[i] - projectedPoints[i]);

        // squared error
        totalError += err * err;
    }

    double meanReprojectionError = std::sqrt(totalError / centroids.size());
    return meanReprojectionError;
}

cv::Mat BaseLedMotionEstimator::getBoundsMask(const cv::Mat &hsvFrame)
{
    cv::Mat mask;
    cv::inRange(hsvFrame, hsvLowerBound_, hsvUpperBound_, mask);

    // Apply Gaussian blur before morphology
    // As done in the Faessler paper
    // Smooths contours and fewer false detections
    cv::GaussianBlur(mask, mask, cv::Size(5, 5), 2.0);

    // clean the mask
    cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);  // removes noise
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2); // fill holes

    return mask;
}

std::vector<Contour> BaseLedMotionEstimator::getContours(const cv::Mat &mask, const unsigned long maximumContourCount)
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

std::vector<cv::Point2f> BaseLedMotionEstimator::calculateContourCentroids(std::vector<Contour> contours)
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
                // m.m00 = spatial moment (area)
                // m.m10 = sum of x-coordinates weighted by pixel intensity (1.0 in binary mask)
                // m.m01 = sum of y-coordinates weighted by pixel intensity
                // Centroid (x, y) = (m10 / m00, m01 / m00)
                // Seen in the Faessler paper
                cv::Point2f centroid(m.m10 / m.m00, m.m01 / m.m00);
                currentPoints.push_back(centroid);
            }
        }
    }

    return currentPoints;
}

void BaseLedMotionEstimator::sortCentroids(std::vector<cv::Point2f> &centroids)
{
    if (centroids.size() != 5)
        throw std::runtime_error("Expected exactly 5 centroids");

    // Sort by y-coordinate (top to bottom)
    std::sort(centroids.begin(), centroids.end(), [](const cv::Point2f &a, const cv::Point2f &b) { return a.y < b.y; });

    // Extract middle and bottom slices
    auto middleBegin = centroids.begin() + 1;
    auto bottomBegin = centroids.begin() + 3;

    // Sort middle and bottom rows by x-coordinate (left to right)
    std::sort(middleBegin, middleBegin + 2, [](const cv::Point2f &a, const cv::Point2f &b) { return a.x < b.x; });
    std::sort(bottomBegin, bottomBegin + 2, [](const cv::Point2f &a, const cv::Point2f &b) { return a.x < b.x; });
}

void BaseLedMotionEstimator::drawDetectedContours(std::vector<Contour> &contours, cv::Mat videoFrame)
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

void BaseLedMotionEstimator::drawOpticalFlow(const cv::Mat &videoFrame, const std::vector<cv::Point2f> &centroids,
                                             const std::vector<cv::Point2f> &nextPoints,
                                             const std::vector<uchar> &status)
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

const cv::Mat &BaseLedMotionEstimator::getTranslation() const { return translation_; }

const cv::Mat &BaseLedMotionEstimator::getRotation() const { return rotation_; }

const cv::Mat &BaseLedMotionEstimator::getTranslationDelta() const { return translationDelta_; }

const cv::Mat &BaseLedMotionEstimator::getRotationDelta() const { return rotationDelta_; }
