#include "ament_index_cpp/get_package_share_directory.hpp"
#include "teleop_tracking/faessler_led_motion_estimator.hpp"
#include "teleop_tracking/faessler_utils.hpp"
#include <array>
#include <cstddef>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/logging.hpp>

using namespace teleop_tracking;
using namespace faessler_utils;

using Correspondences = Correspondences;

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
void sortCentroids(std::vector<Point2f> &centroids)
{
    if (centroids.size() != 5)
        throw std::runtime_error("Expected exactly 5 centroids");

    // Sort by y-coordinate (top to bottom)
    std::sort(centroids.begin(), centroids.end(), [](const Point2f &a, const Point2f &b) { return a.y < b.y; });

    // Extract middle and bottom slices
    auto middleBegin = centroids.begin() + 1;
    auto bottomBegin = centroids.begin() + 3;

    // Sort middle and bottom rows by x-coordinate (left to right)
    std::sort(middleBegin, middleBegin + 2, [](const Point2f &a, const Point2f &b) { return a.x < b.x; });
    std::sort(bottomBegin, bottomBegin + 2, [](const Point2f &a, const Point2f &b) { return a.x < b.x; });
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
    // initialize Lucas Kanade variables
    lastDetections_.resize(ledWorldCoords_.size());

    // camera calibration
    loadCalibrationMatrices();

    // determine the minimum number of votes for histogram voting
    minimumHistogramVoteLimit_ = static_cast<size_t>(
        MIN_VOTE_LIMIT_FACTOR * static_cast<float>(calculateCombinations(ledWorldCoords_.size(), 3)));

    // calculate all possible permutations of LED coordinates
    std::vector<std::array<std::size_t, 3>> permutations = retrievePermutationsOfThreeIndices(ledWorldCoords_.size());

    // find the unused LEDs in each permutation
    for (const auto &permutation : permutations)
    {
        std::vector<std::size_t> unusedPointsIndices = getMissingIndices(permutation, ledWorldCoords_.size());
        ledWorldCoordsPermutations_.emplace_back(Led3dCombo{std::move(permutation), std::move(unusedPointsIndices)});
    }

    RCLCPP_INFO(logger_, "Generated %zu LED permutations:", ledWorldCoordsPermutations_.size());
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
        std::vector<Point2f> detections = calculateContourCentroids(contours);
        sortCentroids(detections);
        Correspondences correspondences;

        if (lastDetections_.size() == 5)
        {
            // First step: carry out Lucas-Kanade if possible
            auto result = getCorrespondencesLucasKanade(videoFrame, detections);
            correspondences = std::move(*result);
        }

        // Second step: if Lucas-Kanade fails or this is the first time
        // we are running this algorithm then carry out brute force tracking
        if (correspondences.size() > 0)
        {
            // brute force correspondence step
            correspondences = getCorrespondencesBruteForce(detections);
        }

#if DEBUG_SHOW_RVEC_TVEC == 1
        // DRAW CORRESPONDENCE RVEC AND TVEC PROJECTIONS BEGIN =============================================
        for (size_t i = 0; i < DEBUG_RVECS.size(); ++i)
        {
            cv::Mat imageCopy = videoFrame.clone(); // use the image you used to get detections

            std::vector<Point2f> projected;
            cv::projectPoints(ledWorldCoords_, DEBUG_RVECS[i], DEBUG_TVECS[i], intrinsicMatrixK_, distortionMatrix_,
                              projected);

            // Draw projected LED positions in green
            for (size_t j = 0; j < projected.size(); ++j)
            {
                Point2f pt = projected[j];

                if (j == DEBUG_PROJECTED_LED_INDEX[i])
                    // if this point is the one used to check projection
                    // // colour it blue
                    cv::circle(imageCopy, pt, 4, cv::Scalar(255, 0, 0), -1);
                else
                    // otherwise, green
                    cv::circle(imageCopy, pt, 4, cv::Scalar(0, 255, 0), -1);
            }

            // Draw actual detections in red
            for (const auto &pt : detections)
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
        // // DRAW CORRESPONDENCE RVEC AND TVEC PROJECTIONS END =============================================
#endif
        // save correspondences for the next step
        if (!correspondences.empty())
        {
            lastCorrespondences_ = correspondences;
            lastDetections_ = detections;
        }

        std::vector<Point3f> objectPoints;
        std::vector<Point2f> imagePoints;
        RCLCPP_INFO(logger_, "Correspondences:");
        for (const auto &correspondence : correspondences)
        {
            Point3f worldCoord = ledWorldCoords_[correspondence.objectPointIndex];
            Point2f detectionCoord = detections[correspondence.imagePointIndex];

            RCLCPP_INFO(logger_, "LED[%zu]: {%f, %f, %f} <----> Detection[%zu]: {%f, %f}",
                        correspondence.objectPointIndex, worldCoord.x, worldCoord.y, worldCoord.z,
                        correspondence.imagePointIndex, detectionCoord.x, detectionCoord.y);

            objectPoints.push_back(worldCoord);
            imagePoints.push_back(detectionCoord);
        }

        // carry out pose estimation from correspondences
        cv::Mat rvec, tvec;
        bool pnpSuccess = false;
        if (objectPoints.size() >= 4)
        {
            pnpSuccess = cv::solvePnPRansac(objectPoints, imagePoints, intrinsicMatrixK_, distortionMatrix_, rvec, tvec,
                                            false, cv::SOLVEPNP_EPNP);
        }

        if (pnpSuccess)
        {
            double reprojectionErr = calculateReprojectionError(rvec, tvec, detections);
            RCLCPP_INFO(logger_, "Reprojection error: %f", reprojectionErr);

            translationDelta_ = translation_ - tvec;
            rotationDelta_ = rotation_ - rvec;

            translation_ = tvec.clone();
            rotation_ = rvec.clone();

            result.success = true;
            result.reprojectionErr = reprojectionErr;

            // visualization code
            if (debugVisualizeEnable)
            {
                std::vector<Point3f> axes = {
                    {20, 0, 0}, // X axis (red)
                    {0, 20, 0}, // Y axis (green)
                    {0, 0, 20}  // Z axis (blue)
                };

                std::vector<Point2f> axesProjection;
                cv::projectPoints(axes, rvec, tvec, intrinsicMatrixK_, distortionMatrix_, axesProjection);

                // find which detection corresponds to LED0
                size_t detectionForLed0Idx = static_cast<size_t>(-1);
                for (const auto &correspondence : correspondences)
                {
                    if (correspondence.objectPointIndex == 0)
                    {
                        detectionForLed0Idx = correspondence.imagePointIndex;
                        break;
                    }
                }

                if (detectionForLed0Idx != static_cast<size_t>(-1))
                {
                    cv::line(videoFrame, detections[0], axesProjection[0], cv::Scalar(0, 0, 255), 2); // X
                    cv::line(videoFrame, detections[0], axesProjection[1], cv::Scalar(0, 255, 0), 2); // Y
                    cv::line(videoFrame, detections[0], axesProjection[2], cv::Scalar(255, 0, 0), 2); // Z
                }
            }
        }

        // Show the result
        if (debugVisualizeEnable)
        {
            drawDetectedContours(contours, videoFrame);

            // draw the index of each detection on the mask
            for (size_t i = 0; i < detections.size(); ++i)
            {
                std::string text = std::to_string(i);
                Point2f point = detections[i];
                cv::Scalar color(0, 0, 255);
                cv::putText(mask, text, point, cv::FONT_HERSHEY_SIMPLEX, 0.4, color, 2);
            }

            // Draw LED index at each matched detection point
            for (const auto &correspondence : correspondences)
            {
                size_t ledIdx = correspondence.objectPointIndex;
                size_t detectionIdx = correspondence.imagePointIndex;

                Point2f pos = detections[detectionIdx];

                // Convert LED index to string
                std::string text = std::to_string(ledIdx);
                cv::Scalar color(0, 0, 255);

                // Draw index text at detection location
                cv::putText(videoFrame, text, pos, cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
            }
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

std::optional<Correspondences>
FaesslerLedMotionEstimator::getCorrespondencesLucasKanade(const cv::Mat &videoFrame,
                                                          const std::vector<Point2f> &detections)
{
    bool lucasKanadeOk = false;
    if (lastDetections_.size() == 5)
    {
        std::vector<Point2f> predictedDetections = predictLucasKanade(videoFrame, detections);
        lucasKanadeOk = (predictedDetections.size() > 0);
        for (size_t i = 0; i < predictedDetections.size(); ++i)
        {
            float distance = cv::norm(detections[i] - predictedDetections[i]);
            if (distance > LK_EUCLIDEAN_DISTANCE_LIMIT)
            {
                lucasKanadeOk = false;
                break;
            }
        }

        if (lucasKanadeOk)
        {
            // reuse the same correspondences
            return lastCorrespondences_;
        }
    }

    return std::nullopt;
}

Correspondences FaesslerLedMotionEstimator::getCorrespondencesBruteForce(const std::vector<Point2f> &detections) const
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

    // for (size_t i = 0; i < detectioncombosIndices.size(); ++i)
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
            const auto imagePoints = extractVecByIndices<Point2f>(detections, detectionComboIndices);
            const auto objectPoints = extractVecByIndices<Point3f>(ledWorldCoords_, ledCoordsIndices);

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
                    std::vector<Point3f> inputPoint = {ledWorldCoords_[unusedLedIndex]};
                    std::vector<Point2f> projectedPoints;

                    cv::projectPoints(inputPoint, rvec, tvec, intrinsicMatrixK_, distortionMatrix_, projectedPoints);
                    Point2f projectedPoint = projectedPoints[0];

                    // compare each projection with all detections
                    for (size_t detectionIdx = 0; detectionIdx < detections.size(); ++detectionIdx)
                    {

                        Point2f detection = detections[detectionIdx];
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
            RCLCPP_DEBUG(logger_, "histogram[%zu][%zu] = %zu", i, j, histogram[i][j]);
        }
    }

    return selectBestHistogramMatches(histogram, numLEDs, numDetections);
}

Correspondences
FaesslerLedMotionEstimator::selectBestHistogramMatches(const std::vector<std::vector<size_t>> &histogram,
                                                       const size_t numLEDs, const size_t numDetections) const
{
    // flattened histogram
    std::vector<MatchVote> allVotes;

    // Flatten the histogram
    for (size_t ledIdx = 0; ledIdx < numLEDs; ++ledIdx)
    {
        for (size_t detectionIdx = 0; detectionIdx < numDetections; ++detectionIdx)
        {
            size_t votes = histogram[ledIdx][detectionIdx];
            if (votes >= minimumHistogramVoteLimit_) // only choose with enough confidence
            {
                allVotes.push_back({ledIdx, detectionIdx, votes});
            }
            else
            {
                RCLCPP_DEBUG(logger_, "Rejected match: LED[%zu] <--> Detection[%zu] with %zu votes (min = %zu)", ledIdx,
                             detectionIdx, votes, minimumHistogramVoteLimit_);
            }
        }
    }

    // Sort by vote count (highest first)
    std::sort(allVotes.begin(), allVotes.end(),
              [](const MatchVote &a, const MatchVote &b) { return a.votes > b.votes; });

    // tracks assignments
    std::vector<bool> ledAssigned(numLEDs, false);
    std::vector<bool> detectionAssigned(numDetections, false);

    // return vector for final correspondences
    Correspondences correspondences;

    for (const MatchVote &vote : allVotes)
    {
        if (!ledAssigned[vote.ledIdx] && !detectionAssigned[vote.detectionIdx])
        {
            correspondences.emplace_back(LedCorrespondence{vote.ledIdx, vote.detectionIdx});
            ledAssigned[vote.ledIdx] = true;
            detectionAssigned[vote.detectionIdx] = true;
        }
    }

    return correspondences;
}

std::vector<Point2f> FaesslerLedMotionEstimator::predictLucasKanade(const cv::Mat &videoFrame,
                                                                    const std::vector<Point2f> &detections)
{
    std::vector<Point2f> nextPoints;

    // convert video frame to grayscale
    cv::Mat grayFrame;
    cv::cvtColor(videoFrame, grayFrame, cv::COLOR_BGR2GRAY);

    if (detections.size() != lastDetections_.size())
    {
        RCLCPP_WARN(logger_, "Lucas Kanade prediction assumes all LEDs are detected!");
        return nextPoints; // return empty vector
    }

    // Lucas-Kanade optical flow
    if (!lastDetections_.empty())
    {
        std::vector<uchar> status;
        std::vector<float> err;

        cv::calcOpticalFlowPyrLK(prevGrayFrame_, grayFrame, lastDetections_, nextPoints, status, err);
    }
    prevGrayFrame_ = grayFrame.clone();

    return nextPoints;
}

double FaesslerLedMotionEstimator::calculateReprojectionError(const cv::Mat &rvec, const cv::Mat &tvec,
                                                              const std::vector<Point2f> &centroids) const
{
    std::vector<Point2f> projectedPoints;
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

Contours FaesslerLedMotionEstimator::getContours(const cv::Mat &mask, const unsigned long maximumContourCount)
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

std::vector<Point2f> FaesslerLedMotionEstimator::calculateContourCentroids(std::vector<Contour> contours)
{
    std::vector<Point2f> currentPoints;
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
                Point2f centroid(m.m10 / m.m00, m.m01 / m.m00);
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
            Point2f center;
            float radius;
            cv::minEnclosingCircle(contours[i], center, radius);
            cv::circle(videoFrame, center, static_cast<int>(radius), cv::Scalar(0, 255, 0), 2);
        }
    }
}

void FaesslerLedMotionEstimator::drawOpticalFlow(const cv::Mat &videoFrame, const std::vector<Point2f> &centroids,
                                                 const std::vector<Point2f> &nextPoints,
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
            cv::arrowedLine(videoFrame, lastDetections_[i], nextPoints[i], cv::Scalar(0, 0, 255), 2);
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
