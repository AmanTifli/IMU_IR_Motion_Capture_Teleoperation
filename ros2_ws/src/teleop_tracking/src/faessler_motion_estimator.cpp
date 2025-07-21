#include "ament_index_cpp/get_package_share_directory.hpp"
#include "teleop_tracking/faessler_led_motion_estimator.hpp"
#include "teleop_tracking/faessler_utils.hpp"
#include <array>
#include <cstddef>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <rclcpp/logging.hpp>

using namespace teleop_tracking;
using namespace faessler_utils;

#define DEBUG_SHOW_RVEC_TVEC 0

namespace
{
static const unsigned long MAX_TRACKED_POINTS = 5;

static std::vector<cv::Mat> DEBUG_TVECS;
static std::vector<cv::Mat> DEBUG_RVECS;
static std::vector<size_t> DEBUG_PROJECTED_LED_INDEX;
static double DEBUG_SUCCESSFUL_PROJECTION_ERROR_TOTAL = 0;
static double DEBUG_SUCCESSFUL_PROJECTION_COUNT = 0;
} // namespace

// DELETE LATER
void sortCentroids(std::vector<cv::Point2f> &centroids)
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
    std::vector<std::array<std::size_t, 3>> permutations = retrievePermutationsOfThreeIndices(ledWorldCoords_.size());
    // size_t expectedPermutations = calculatePermutations(ledWorldCoords_.size(), 3);
    // if (permutations.size() != expectedPermutations)
    // {
    //     RCLCPP_WARN(logger_, "Not enough permutations! Expected: %zu Actual: %zu", expectedPermutations,
    //                 permutations.size());
    // }

    // find the unused LEDs in each combination
    for (const auto &permutation : permutations)
    {
        std::vector<std::size_t> unusedPointsIndices = getMissingIndices(permutation, ledWorldCoords_.size());
        ledWorldCoordsPermutations_.emplace_back(Led3dCombo{std::move(permutation), std::move(unusedPointsIndices)});
    }

    RCLCPP_INFO(logger_, "Generated %zu LED permutations:", ledWorldCoordsPermutations_.size());

    // for (size_t i = 0; i < ledWorldCoordsPermutations_.size(); ++i)
    // {
    //     const auto &perm = ledWorldCoordsPermutations_[i];
    //     RCLCPP_INFO(logger_, "Permutation %zu: [%zu, %zu, %zu] Unused: [%zu, %zu]", i, perm.combinationIndices[0],
    //                 perm.combinationIndices[1], perm.combinationIndices[2], perm.unusedIndices[0],
    //                 perm.unusedIndices[1]);
    // }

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

    std::ostringstream k_stream;
    k_stream << intrinsicMatrixK_;

    std::ostringstream dist_stream;
    dist_stream << distortionMatrix_;

    RCLCPP_INFO(logger_, "Loaded Intrinsic Matrix K:\n%s", k_stream.str().c_str());
    RCLCPP_INFO(logger_, "Loaded Distortion Coefficients:\n%s", dist_stream.str().c_str());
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
        sortCentroids(centroids);

        // brute force correspondence step
        std::vector<LedCorrespondence> correspondences = determineCorrespondences(centroids);

#if DEBUG_SHOW_RVEC_TVEC == 1
        // DRAW CORRESPONDENCE RVEC AND TVEC PROJECTIONS =============================================
        for (size_t i = 0; i < DEBUG_RVECS.size(); ++i)
        {
            cv::Mat imageCopy = videoFrame.clone(); // use the image you used to get detections

            std::vector<cv::Point2f> projected;
            cv::projectPoints(ledWorldCoords_, DEBUG_RVECS[i], DEBUG_TVECS[i], intrinsicMatrixK_, distortionMatrix_,
                              projected);

            // Draw projected LED positions in green
            for (size_t j = 0; j < projected.size(); ++j)
            {
                cv::Point2f pt = projected[j];

                if (j == DEBUG_PROJECTED_LED_INDEX[i])
                    // if this point is the one used to check projection
                    // // colour it blue
                    cv::circle(imageCopy, pt, 4, cv::Scalar(255, 0, 0), -1);
                else
                    // otherwise, green
                    cv::circle(imageCopy, pt, 4, cv::Scalar(0, 255, 0), -1);
            }

            // Draw actual detections in red
            for (const auto &pt : centroids)
            {
                cv::circle(imageCopy, pt, 4, cv::Scalar(0, 0, 255), 1);
            }

            // Optional: label index
            cv::putText(imageCopy, "Pose idx: " + std::to_string(i), cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                        cv::Scalar(255, 255, 255), 2);

            cv::imshow("P3P Pose Check" + std::to_string(i), imageCopy);
            cv::waitKey(0); // pauses until you press a key
            cv::destroyAllWindows();
        }
        // // DRAW CORRESPONDENCE RVEC AND TVEC PROJECTIONS =============================================
#endif
        RCLCPP_INFO(logger_, "Correspondences:");
        for (const auto &correspondence : correspondences)
        {
            cv::Point3f worldCoord = ledWorldCoords_[correspondence.objectPointIndex];
            cv::Point2f centroidCoord = centroids[correspondence.imagePointIndex];

            RCLCPP_INFO(logger_, "LED[%zu]: {%f, %f, %f} <----> Detection[%zu]: {%f, %f}",
                        correspondence.objectPointIndex, worldCoord.x, worldCoord.y, worldCoord.z,
                        correspondence.imagePointIndex, centroidCoord.x, centroidCoord.y);
        }

        // Show the result
        if (debugVisualizeEnable)
        {
            drawDetectedContours(contours, videoFrame);

            // Draw LED index at each matched detection point
            for (const auto &correspondence : correspondences)
            {
                size_t ledIdx = correspondence.objectPointIndex;
                size_t detectionIdx = correspondence.imagePointIndex;

                cv::Point2f pos = centroids[detectionIdx];

                // Convert LED index to string
                std::string text = std::to_string(ledIdx);
                cv::Scalar color(0, 0, 255);

                // Draw index text at detection location
                cv::putText(videoFrame, text, pos, cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
            }
        }

        if (correspondences.size() == ledWorldCoords_.size())
        {
            result.success = true;
        }
    }

    // always show even when not all contours are detected
    if (debugVisualizeEnable)
    {
        cv::imshow("Mask", mask);
        cv::imshow("Video feed", videoFrame);
        cv::waitKey(1);
    }

    return result;
}

std::vector<LedCorrespondence>
FaesslerLedMotionEstimator::determineCorrespondences(const std::vector<cv::Point2f> &detections) const
{
    DEBUG_TVECS.clear();
    DEBUG_RVECS.clear();
    DEBUG_SUCCESSFUL_PROJECTION_COUNT = 0;
    DEBUG_SUCCESSFUL_PROJECTION_ERROR_TOTAL = 0;

    RCLCPP_INFO(
        logger_,
        "======================================================================================================");
    // init histogram
    size_t numLEDs = ledWorldCoords_.size();
    size_t numDetections = detections.size();
    std::vector<std::vector<size_t>> histogram(numLEDs, std::vector<size_t>(numDetections, 0));

    // RCLCPP_INFO(logger_, "Starting correspondence algorithm with %zu detections and %zu LEDs.", numDetections,
    // numLEDs);

    // compute all combinations of detections
    std::vector<std::array<std::size_t, 3>> detectionCombosIndices =
        retrieveCombinationsOfThreeIndices(detections.size());

    RCLCPP_INFO(logger_, "Generated %zu detection combinations:", detectionCombosIndices.size());

    // for (size_t i = 0; i < detectionCombosIndices.size(); ++i)
    // {
    //     const auto &combo = detectionCombosIndices[i];
    //     RCLCPP_INFO(logger_, "Combo %zu: [%zu, %zu, %zu]", i, combo[0], combo[1], combo[2]);
    // }

    // RCLCPP_INFO(logger_, "Generated %zu detection combinations of 3.", detectionCombosIndices.size());

    size_t debug_totalP3PCalls = 0;
    size_t debug_successfulP3P = 0;
    size_t debug_totalVotes = 0;

    // correspondence algorithm
    for (const std::array<std::size_t, 3> &detectionComboIndices : detectionCombosIndices)
    {
        for (const Led3dCombo &ledCoordsPermutation : ledWorldCoordsPermutations_)
        {
            const std::array<size_t, 3> &ledCoordsIndices = ledCoordsPermutation.combinationIndices;
            const std::vector<size_t> &unusedLedsIndices = ledCoordsPermutation.unusedIndices;

            // get points from indices
            const auto imagePoints = extractVecByIndices<cv::Point2f>(detections, detectionComboIndices);
            const auto objectPoints = extractVecByIndices<cv::Point3f>(ledWorldCoords_, ledCoordsIndices);

            ++debug_totalP3PCalls;

            // carry out P3P to get four solutions
            std::vector<cv::Mat> rvecs, tvecs;
            bool success = cv::solveP3P(objectPoints, imagePoints, intrinsicMatrixK_, distortionMatrix_, rvecs, tvecs,
                                        cv::SOLVEPNP_P3P);

            // if P3P was not sucessful move onto the next set of permutations
            if (!success || rvecs.empty())
            {
                // RCLCPP_INFO(logger_, "P3P failed for combination.");
                continue;
            }
            ++debug_successfulP3P;
            // RCLCPP_INFO(logger_, "P3P success: %zu pose(s) returned.", rvecs.size());

            // each solution of P3P
            for (size_t i = 0; i < rvecs.size(); i++)
            {
                const cv::Mat &rvec = rvecs[i];
                const cv::Mat &tvec = tvecs[i];
                bool found = false;

                // project the unused LEDs to see if they "fit" the expected pattern
                for (const size_t &unusedLedIndex : unusedLedsIndices)
                {
                    // actually just one 3D point to one 2D point but opencv wants a vector
                    std::vector<cv::Point3f> inputPoint = {ledWorldCoords_[unusedLedIndex]};
                    std::vector<cv::Point2f> projectedPoints;

                    cv::projectPoints(inputPoint, rvec, tvec, intrinsicMatrixK_, distortionMatrix_, projectedPoints);
                    cv::Point2f projectedPoint = projectedPoints[0];

                    // compare each projection with all detections
                    for (size_t detectionIdx = 0; detectionIdx < detections.size(); ++detectionIdx)
                    {

                        cv::Point2f detection = detections[detectionIdx];
                        float dx = detection.x - projectedPoint.x;
                        float dy = detection.y - projectedPoint.y;

                        // squared euclidean distance
                        float dist2 = dx * dx + dy * dy;

                        // use squared threshold to avoid costly std::sqrt
                        if (dist2 < SQUARED_CORRESPONDANCE_THRESHOLD)
                        {
                            ++histogram[unusedLedIndex][detectionIdx];
                            ++debug_totalVotes;

                            DEBUG_RVECS.push_back(rvec.clone());
                            DEBUG_TVECS.push_back(tvec.clone());
                            DEBUG_PROJECTED_LED_INDEX.push_back(unusedLedIndex);
                            DEBUG_SUCCESSFUL_PROJECTION_ERROR_TOTAL += dist2;
                            ++DEBUG_SUCCESSFUL_PROJECTION_COUNT;

                            found = true;
                        }
                    }
                }

                if (found)
                {
                    ++histogram[ledCoordsIndices[0]][detectionComboIndices[0]];
                    ++histogram[ledCoordsIndices[1]][detectionComboIndices[1]];
                    ++histogram[ledCoordsIndices[2]][detectionComboIndices[2]];
                    debug_totalVotes += 3;
                }
            }
        }
    } // end for loop

    RCLCPP_INFO(logger_, "Average reprojection error on success %f",
                DEBUG_SUCCESSFUL_PROJECTION_ERROR_TOTAL / DEBUG_SUCCESSFUL_PROJECTION_COUNT);

    RCLCPP_INFO(logger_, "Total P3P calls: %zu, successful: %zu, total votes: %zu", debug_totalP3PCalls,
                debug_successfulP3P, debug_totalVotes);

    // print the histogram here
    for (size_t i = 0; i < numLEDs; ++i)
    {
        for (size_t j = 0; j < numDetections; ++j)
        {
            RCLCPP_INFO(logger_, "histogram[%zu][%zu] = %zu", i, j, histogram[i][j]);
        }
    }

    // // Stores final correspondences: {ledIndex, detectionIndex}
    std::vector<LedCorrespondence> correspondences;

    // Track which detections have already been assigned
    std::vector<bool> detectionUsed(numDetections, false);

    // For each LED, find the detection with the highest vote that hasn't already been assigned
    for (size_t ledIdx = 0; ledIdx < numLEDs; ++ledIdx)
    {
        size_t bestDetection = -1;
        size_t bestVotes = 0;

        for (size_t detectionIdx = 0; detectionIdx < numDetections; ++detectionIdx)
        {
            if (detectionUsed[detectionIdx])
                continue;

            size_t votes = histogram[ledIdx][detectionIdx];
            if (votes > bestVotes)
            {
                bestVotes = votes;
                bestDetection = detectionIdx;
            }
        }

        if (bestDetection != static_cast<size_t>(-1))
        {
            correspondences.emplace_back(LedCorrespondence{ledIdx, bestDetection});
            detectionUsed[bestDetection] = true;
        }
    }

    return correspondences;
}

double FaesslerLedMotionEstimator::calculateReprojectionError(const cv::Mat &rvec, const cv::Mat &tvec,
                                                              const std::vector<cv::Point2f> &centroids) const
{
    std::vector<cv::Point2f> projectedPoints;
    cv::projectPoints(ledWorldCoords_, rvec, tvec, intrinsicMatrixK_, distortionMatrix_, projectedPoints);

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

FaesslerLedMotionEstimator::~FaesslerLedMotionEstimator() { cv::destroyAllWindows(); }
