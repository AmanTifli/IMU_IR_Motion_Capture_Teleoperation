#include "ament_index_cpp/get_package_share_directory.hpp"
#include "teleop_tracking/combinations.hpp"
#include "teleop_tracking/faessler_led_motion_estimator.hpp"
#include <array>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <rclcpp/logging.hpp>
#include <unordered_map>

using namespace teleop_tracking;
using namespace faessler_utils;

namespace
{
static const unsigned long MAX_TRACKED_POINTS = 5;
}

struct Point3fHash
{
    std::size_t operator()(const cv::Point3f &pt) const
    {
        std::size_t h1 = std::hash<float>{}(pt.x);
        std::size_t h2 = std::hash<float>{}(pt.y);
        std::size_t h3 = std::hash<float>{}(pt.z);
        // Combine the hashes
        return h1 ^ (h2 << 1) ^ (h3 << 2);
    }
};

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

    // calculate all possible permutations of LED coordinates
    std::vector<std::array<std::size_t, 3>> permutations = retrievePermutationsOfThreeIndices(objectPoints_.size());
    size_t expectedPermutations = calculatePermutations(objectPoints_.size(), 3);
    if (permutations.size() != expectedPermutations)
    {
        RCLCPP_WARN(logger_, "Not enough permutations! Expected: %zu Actual: %zu", expectedPermutations,
                    permutations.size());
    }

    // find the unused LEDs in each combination
    for (const auto &permutation : permutations)
    {
        std::vector<std::size_t> unusedPointsIndices = getMissingIndices(permutation, objectPoints_.size());
        ledPositionPermutations_.emplace_back(std::move(permutation), std::move(unusedPointsIndices));
    }

    RCLCPP_INFO(logger_, "FaesslerLedMotionEstimator successfully initialized");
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

        // brute force correspondence step
        CorrespondanceResult correspondence = determineCorrespondences(centroids);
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

CorrespondanceResult
FaesslerLedMotionEstimator::determineCorrespondences(const std::vector<cv::Point2f> &detections) const
{
    // Histogram implemented as a hashtable.
    // Each 3D point of the LED is a key and a vector keeps track of the
    // correspondence hits such that the index is the detection id.
    std::unordered_map<cv::Point3f, std::vector<size_t>, Point3fHash> histogram;
    for (const auto &pt : objectPoints_)
    {
        // initialize with all zeros
        histogram[pt] = std::vector<size_t>(detections.size(), 0);
    }

    // compute all combinations of detections
    std::vector<std::array<cv::Point2f, 3>> detectionCombinations = retrieveCombinationsOfThree(detections);
    std::vector<std::vector<cv::Point2f>> unusedCentroids;
    for (const auto &combination : detectionCombinations)
    {
        unusedCentroids.push_back(getCollectionDifference(detections, combination));
    }

    // sanity check
    size_t expectedCombinations = calculateCombinations(detections.size(), 3);
    if (detectionCombinations.size() != expectedCombinations)
    {
        RCLCPP_WARN(logger_, "Not enough combinations! Expected %zu Actual: %zu", expectedCombinations,
                    detectionCombinations.size());
    }

    // correspondence algorithm
    for (const auto &detectionCombo : detectionCombinations)
    {
        for (const auto &ledPositionPermutation : ledPositionPermutations_)
        {
            const std::array<cv::Point3f, 3> &ledPositions = ledPositionPermutation.combination;
            const std::vector<cv::Point3f> &unusedLeds = ledPositionPermutation.unused;

            // carry out P3P to get four solutions
            std::vector<cv::Point2f> imagePoints(detectionCombo.begin(), detectionCombo.end());
            std::vector<cv::Point3f> objectPoints(ledPositions.begin(), ledPositions.end());

            std::vector<cv::Mat> rvecs, tvecs;
            bool success = cv::solvePnPGeneric(objectPoints, imagePoints, intrinsicMatrixK_, distortionMatrix_, rvecs,
                                               tvecs, false, cv::SOLVEPNP_P3P);

            // if P3P was not sucessful move onto the next set of permutations
            if (!success || rvecs.empty())
            {
                continue;
            }

            // each solution of P3P
            for (size_t i = 0; i < rvecs.size(); i++)
            {
                const cv::Mat &rvec = rvecs[i];
                const cv::Mat &tvec = tvecs[i];

                bool found = false;
                for (const cv::Point3f unusedLed : unusedLeds)
                {
                    std::vector<cv::Point2f> projectedPoints;
                    cv::projectPoints(ledPositions, rvec, tvec, intrinsicMatrixK_, distortionMatrix_, projectedPoints);

                    // compare each projection with all detections
                    for (const cv::Point2f &projection : projectedPoints)
                    {
                        size_t detectionsIndex = 0;
                        for (const cv::Point2f &detection : detections)
                        {
                            float dx = detection.x - projection.x;
                            float dy = detection.y - projection.y;

                            // squared euclidean distance
                            float dist2 = dx * dx + dy * dy;

                            // use squared threshold to avoid costly std::sqrt
                            if (dist2 < SQUARED_CORRESPONDANCE_THRESHOLD)
                            {
                                ++histogram[unusedLed][detectionsIndex];

                                found = true;
                            }

                            ++detectionsIndex;
                        }
                    }
                }

                if (found)
                {
                    // TODO inc(histogram(L_3, D_3))
                }
            }
        }
    } // end for loop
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

std::vector<std::size_t> FaesslerLedMotionEstimator::getMissingIndices(std::array<std::size_t, 3> usedIndices,
                                                                       size_t N) const
{
    std::vector<std::size_t> missingIndices;
    for (size_t i = 0; i < N; ++i)
    {
        bool foundIndex = false;
        for (size_t j = 0; j < usedIndices.size(); ++j)
        {
            if (usedIndices[j] == i)
            {
                foundIndex = true;
                break;
            }
        }

        if (!foundIndex)
        {
            missingIndices.push_back(i);
        }
    }

    return missingIndices;
}

const cv::Mat &FaesslerLedMotionEstimator::getTranslation() const { return translation_; }

const cv::Mat &FaesslerLedMotionEstimator::getRotation() const { return rotation_; }

const cv::Mat &FaesslerLedMotionEstimator::getTranslationDelta() const { return translationDelta_; }

const cv::Mat &FaesslerLedMotionEstimator::getRotationDelta() const { return rotationDelta_; }
