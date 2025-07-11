#include "ament_index_cpp/get_package_share_directory.hpp"
#include "teleop_tracking/combinations.h"
#include "teleop_tracking/faessler_led_motion_estimator.hpp"
#include <array>
#include <opencv2/core/types.hpp>
#include <rclcpp/logging.hpp>

using namespace teleop_tracking;

namespace
{
static const unsigned long MAX_TRACKED_POINTS = 5;
}

FaesslerLedMotionEstimator::FaesslerLedMotionEstimator(cv::Scalar hsvLowerBound, cv::Scalar hsvUpperBound,
                                                       rclcpp::Logger logger)
    : hsvLowerBound_(hsvLowerBound), hsvUpperBound_(hsvUpperBound), logger_(logger)
{
    initialize();
}

FaesslerLedMotionEstimator::FaesslerLedMotionEstimator(cv::Scalar hsvLowerBound, cv::Scalar hsvUpperBound,
                                                       float minimumContourArea, rclcpp::Logger logger)
    : hsvLowerBound_(hsvLowerBound), hsvUpperBound_(hsvUpperBound), minimumContourArea_(minimumContourArea),
      logger_(logger)
{
    initialize();
}

void FaesslerLedMotionEstimator::initialize()
{
    loadCalibrationMatrices();

    // calculate all possible combinations of three
    led3dCombos_ = combinations_of_three(objectPoints_);
    if (led3dCombos_.size() != 10)
    {
        RCLCPP_WARN(logger_, "Not enough permutations!");
    }
}

void FaesslerLedMotionEstimator::loadCalibrationMatrices()
{
    std::string packagePath = ament_index_cpp::get_package_share_directory("teleop_tracking");
    std::string calibFilePath = packagePath + "/camera_calibration.yaml";
    cv::FileStorage fs(calibFilePath, cv::FileStorage::READ);

    if (!fs.isOpened())
        throw std::runtime_error("Failed to open calibration file at: " + calibFilePath);

    fs["camera_matrix"] >> intrinsicMatrixK_;
    fs["distortion_coefficients"] >> distortionMatrix_;
}

TrackingResult FaesslerLedMotionEstimator::updateVideoTracking(const cv::Mat &videoFrame,
                                                               bool debugVisualizeEnable = false)
{
    // return value struct
    TrackingResult result;

    // Convert the frame from BGR to HSV color space
    cv::Mat hsvFrame;
    cv::cvtColor(videoFrame, hsvFrame, cv::COLOR_BGR2HSV);

    cv::Mat mask = getBoundsMask(hsvFrame);
    std::vector<Contour> contours = getContours(mask, MAX_TRACKED_POINTS);

    // carry out algorithm from the Faessler paper
    if (contours.size() == 5)
    {
        std::vector<cv::Point2f> centroids = calculateContourCentroids(contours);

        // compute all permutations of LEDs
        std::vector<std::array<cv::Point2f, 3>> centroidPermutations = permutations_of_three(centroids);

        // sanity check
        if (centroidPermutations.size() != 60)
        {
            RCLCPP_WARN(logger_, "Not enough permutations (Expected 60)! Permutations found: %zu",
                        centroidPermutations.size());
        }

        for (const auto &imgPts : centroidPermutations)
        {
            for (const auto &objPts : led3dCombos_)
            {

                std::vector<cv::Point2f> imagePoints(imgPts.begin(), imgPts.end());
                std::vector<cv::Point3f> objectPoints(objPts.begin(), objPts.end());

                std::vector<cv::Mat> rvecs, tvecs;
                bool success = cv::solvePnPGeneric(objectPoints, imagePoints,
                                                   intrinsicMatrixK_, // camera intrinsic matrix
                                                   distortionMatrix_, // distortion (or cv::noArray() if skipping)
                                                   rvecs, tvecs,
                                                   false,           // don't use extrinsic guess
                                                   cv::SOLVEPNP_P3P // use OpenCV's P3P solver
                );

                if (!success || rvecs.empty())
                    continue;

                // Each (rvecs[i], tvecs[i]) is a pose candidate
                for (size_t i = 0; i < rvecs.size(); ++i)
                {
                    // TODO:
                    // 1. Project remaining 3D points (LEDs not in objPts)
                    // 2. Compare with unused 2D detections
                    // 3. Score or filter pose
                }
            }
        }
    }

    // // Show the result
    // if (debugVisualizeEnable)
    // {
    //     drawDetectedContours(contours, videoFrame);
    //     cv::imshow("Mask", mask);
    //     cv::imshow("Video feed", videoFrame);
    //     cv::waitKey(1);
    // }

    return result;
}

double FaesslerLedMotionEstimator::calculateReprojectionError(const cv::Mat &rvec, const cv::Mat &tvec,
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

cv::Mat FaesslerLedMotionEstimator::getBoundsMask(const cv::Mat &hsvFrame)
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

std::vector<Contour> FaesslerLedMotionEstimator::getContours(const cv::Mat &mask,
                                                             const unsigned long maximumContourCount)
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

std::vector<cv::Point2f> FaesslerLedMotionEstimator::calculateContourCentroids(std::vector<Contour> contours)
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

void FaesslerLedMotionEstimator::drawDetectedContours(std::vector<Contour> &contours, cv::Mat videoFrame)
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

void FaesslerLedMotionEstimator::drawOpticalFlow(const cv::Mat &videoFrame, const std::vector<cv::Point2f> &centroids,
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

const cv::Mat &FaesslerLedMotionEstimator::getTranslation() const { return translation_; }

const cv::Mat &FaesslerLedMotionEstimator::getRotation() const { return rotation_; }

const cv::Mat &FaesslerLedMotionEstimator::getTranslationDelta() const { return translationDelta_; }

const cv::Mat &FaesslerLedMotionEstimator::getRotationDelta() const { return rotationDelta_; }
