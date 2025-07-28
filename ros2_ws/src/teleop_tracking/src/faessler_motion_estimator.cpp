#include "ament_index_cpp/get_package_share_directory.hpp"
#include "teleop_tracking/faessler_led_motion_estimator.hpp"
#include "teleop_tracking/faessler_utils.hpp"
#include <array>
#include <cstddef>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <optional>
#include <rclcpp/logging.hpp>

using namespace teleop_tracking;
using namespace faessler_utils;

namespace
{
static const unsigned long MAX_TRACKED_POINTS = 5;

static std::vector<cv::Mat> DEBUG_TVECS;
static std::vector<cv::Mat> DEBUG_RVECS;
static Indices DEBUG_PROJECTED_LED_INDEX;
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
    prevDetections.resize(ledWorldCoords_.size());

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

TrackingResult FaesslerLedMotionEstimator::update(const cv::Mat &videoFrame, bool debugVisualizeEnable = false)
{
    // return value struct
    TrackingResult result;

    // Convert the frame from BGR to HSV color space
    cv::Mat hsvFrame;
    cv::cvtColor(videoFrame, hsvFrame, cv::COLOR_BGR2HSV);

    cv::Mat mask = getBoundsMask(hsvFrame);
    std::vector<Contour> contours = getContours(mask, MAX_TRACKED_POINTS);

    // RCLCPP_INFO(logger_, "No. contours: %zu", contours.size());

    // carry out algorithm from the Faessler paper
    if (contours.size() == NUMBER_OF_LEDs)
    {
        const std::vector<Point2f> detections = calculateContourCentroids(contours);
        // sortCentroids(detections);
        std::optional<Correspondences> correspondences = std::nullopt;

        if (prevDetections.size() == NUMBER_OF_LEDs && lastReprojectionError_ < LK_MAXIMUM_PROJECTION_ERROR)
        {
            RCLCPP_INFO(logger_, "Using Lucas-Kanade for correspondence prediction");
            // First step: carry out Lucas-Kanade if possible
            correspondences = getCorrespondencesLucasKanade(videoFrame, detections);
        }

        // Second step: if Lucas-Kanade fails or this is the first time
        // we are running this algorithm then carry out brute force tracking
        if (!correspondences)
        {
            RCLCPP_INFO(logger_, "Using brute force correspondence");

            // brute force correspondence step
            correspondences = getCorrespondencesBruteForce(detections);
        }

        // save correspondences for the next step
        if (correspondences)
        {
            prevCorrespondences_ = *correspondences;
            prevDetections = detections;
        }

        // save the video frame for Lucas-Kanade
        prevVideoFrame_ = videoFrame.clone();

        // carry out pose estimation
        const auto &pnpResult = solvePnPFromCorrespondences(*correspondences, detections);

        if (pnpResult)
        {
            const cv::Mat rvec = pnpResult->rvec;
            const cv::Mat tvec = pnpResult->tvec;

            double reprojectionErr = calculateReprojectionError(rvec, tvec, *correspondences, detections);

            RCLCPP_INFO(logger_, "Reprojection error: %f", reprojectionErr);

            if (reprojectionErr < lowestReprojectionError_)
            {
                lowestReprojectionError_ = reprojectionErr;
            }
            RCLCPP_INFO(logger_, "Lowest reprojection error: %f", lowestReprojectionError_);

            lastReprojectionError_ = reprojectionErr;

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
                for (const auto &correspondence : *correspondences)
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
                cv::putText(mask, text, point, cv::FONT_HERSHEY_SIMPLEX, 0.3, color, 2);
            }

            // Draw LED index at each matched detection point
            for (const auto &correspondence : *correspondences)
            {
                size_t ledIdx = correspondence.objectPointIndex;
                size_t detectionIdx = correspondence.imagePointIndex;

                Point2f pos = detections[detectionIdx];
                pos.y -= 10.0f; // offset a bit

                // Convert LED index to string
                std::ostringstream ossIdx;
                ossIdx << "LED " << ledIdx << " Det " << detectionIdx;
                std::string textIdx = ossIdx.str();
                cv::Scalar color(0, 0, 255);

                // Draw index text
                cv::putText(videoFrame, textIdx, pos, cv::FONT_HERSHEY_SIMPLEX, 0.4, color, 1);

                // draw 2d position text
                std::ostringstream ossCoord;
                ossCoord << "(" << detections[detectionIdx].x << "," << detections[detectionIdx].y << ")";
                pos.y += 10.0f;
                std::string textCoords = ossCoord.str();
                cv::putText(videoFrame, textCoords, pos, cv::FONT_HERSHEY_SIMPLEX, 0.4, color, 1);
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
    if (prevDetections.size() == 5)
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
            return prevCorrespondences_;
        }
    }

    RCLCPP_INFO(logger_, "Lucas-Kanade OK: %d", lucasKanadeOk);
    return std::nullopt;
}

std::vector<Point2f> FaesslerLedMotionEstimator::predictLucasKanade(const cv::Mat &videoFrame,
                                                                    const std::vector<Point2f> &detections)
{
    RCLCPP_INFO(logger_, "Predicting contours using Lucas-Kanade");
    std::vector<Point2f> nextPoints;

    // convert video frame to grayscale
    cv::Mat grayFrame;
    cv::cvtColor(videoFrame, grayFrame, cv::COLOR_BGR2GRAY);

    // convert previous video frame to grayscale
    cv::Mat prevGrayFrame;
    cv::cvtColor(prevVideoFrame_, prevGrayFrame, cv::COLOR_BGR2GRAY);

    if (detections.size() != prevDetections.size())
    {
        RCLCPP_WARN(logger_, "Lucas Kanade prediction assumes all LEDs are detected!");
        return nextPoints; // return empty vector
    }

    // Lucas-Kanade optical flow
    if (!prevDetections.empty())
    {
        std::vector<uchar> status;
        std::vector<float> err;

        cv::calcOpticalFlowPyrLK(prevGrayFrame, grayFrame, prevDetections, nextPoints, status, err);
    }
    prevGrayFrame = grayFrame.clone();

    return nextPoints;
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
    Histogram histogram(numLEDs, Indices(numDetections, 0));

    // compute all combinations of detections
    std::vector<std::array<std::size_t, 3>> detectionCombosIndices =
        retrieveCombinationsOfThreeIndices(detections.size());

    RCLCPP_INFO(logger_, "Generated %zu detection combinations:", detectionCombosIndices.size());

    size_t debug_totalP3PCalls = 0;
    size_t debug_successfulP3P = 0;
    size_t debug_totalVotes = 0;

    // correspondence algorithm
    for (const std::array<std::size_t, 3> &detectionComboIndices : detectionCombosIndices)
    {
        for (const Led3dCombo &ledCoordsPermutation : ledWorldCoordsPermutations_)
        {
            // RCLCPP_INFO(logger_, "Trying: LED[%zu, %zu, %zu] with DET[%zu, %zu, %zu] unused LED[%zu, %zu]",
            //             ledCoordsPermutation.combinationIndices[0], ledCoordsPermutation.combinationIndices[1],
            //             ledCoordsPermutation.combinationIndices[2], detectionComboIndices[0],
            //             detectionComboIndices[1], detectionComboIndices[2], ledCoordsPermutation.unusedIndices[0],
            //             ledCoordsPermutation.unusedIndices[1]);

            const std::array<size_t, 3> &ledCoordsIndices = ledCoordsPermutation.combinationIndices;
            const Indices &unusedLedsIndices = ledCoordsPermutation.unusedIndices;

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

                // attempting to bring more stability ===========================
                // cv::Mat R;
                // cv::Rodrigues(rvec, R);
                // if (cv::determinant(R) < 0)
                // {
                //     RCLCPP_INFO(logger_, "Mirrored pose rejected");
                //     continue; // reject mirrored pose
                // }
                //
                // // Calculate total reprojection error of the initial 3-point match
                // std::vector<Point2f> projectedPoints;
                // cv::projectPoints(objectPoints, rvec, tvec, intrinsicMatrixK_, distortionMatrix_, projectedPoints);
                //
                // float reprojectionErrorTotal = 0.0f;
                // for (size_t k = 0; k < 3; ++k)
                // {
                //     Point2f errorVec = projectedPoints[k] - imagePoints[k];
                //     reprojectionErrorTotal += errorVec.dot(errorVec); // squared distance
                // }
                //
                // float meanReprojError = std::sqrt(reprojectionErrorTotal / 3.0f); // convert to pixel units
                //
                // if (meanReprojError > 8.0f)
                // {
                //     RCLCPP_INFO(logger_, "Pose rejected due to high initial reprojection error: %.2f",
                //     meanReprojError); continue; // bad pose despite passing P3P
                // }
                // attempting to bring more stability ===========================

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
                            // RCLCPP_INFO(logger_, "Voted for LED: %zu with Det: %zu", unusedLedIndex, detectionIdx);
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

                    // RCLCPP_INFO(logger_, "(Triplet) Voted for LED: %zu with Det: %zu", ledCoordsIndices[0],
                    //             detectionComboIndices[0]);
                    // RCLCPP_INFO(logger_, "(Triplet) Voted for LED: %zu with Det: %zu", ledCoordsIndices[1],
                    //             detectionComboIndices[1]);
                    // RCLCPP_INFO(logger_, "(Triplet) Voted for LED: %zu with Det: %zu", ledCoordsIndices[2],
                    //             detectionComboIndices[2]);
                    debug_totalVotes += 3;
                }
            }
        }
    } // end for loop

    RCLCPP_INFO(logger_, "Average reprojection error on success %f",
                DEBUG_SUCCESSFUL_PROJECTION_ERROR_TOTAL / DEBUG_SUCCESSFUL_PROJECTION_COUNT);

    RCLCPP_INFO(logger_, "Total P3P calls: %zu, successful: %zu, total votes: %zu", debug_totalP3PCalls,
                debug_successfulP3P, debug_totalVotes);

    // RCLCPP_INFO(logger_, "Histogram:");
    // for (size_t i = 0; i < numDetections; ++i)
    // {
    //     std::ostringstream oss;
    //     oss << "(Det: " << i << ")";
    //     for (size_t j = 0; j < numLEDs; ++j)
    //     {
    //         oss << "[" << histogram[j][i] << "]";
    //     }
    //     std::string text = oss.str();
    //     RCLCPP_INFO(logger_, "%s", text.c_str());
    // }

    return selectBestHistogramMatches(histogram, numLEDs, numDetections);
}

Correspondences FaesslerLedMotionEstimator::selectBestHistogramMatches(const Histogram &histogram, const size_t numLEDs,
                                                                       const size_t numDetections) const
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

std::optional<PnpPose>
FaesslerLedMotionEstimator::solvePnPFromCorrespondences(const Correspondences &correspondences,
                                                        const std::vector<Point2f> &detections) const
{
    std::vector<Point3f> objectPoints;
    std::vector<Point2f> imagePoints;
    getPointsFromCorrespondences(correspondences, detections, objectPoints, imagePoints);

    if (objectPoints.size() != imagePoints.size())
        RCLCPP_WARN(logger_, "SEVERE: object points and image points dont have the same length!");

    for (size_t i = 0; i < objectPoints.size(); ++i)
    {
        const auto &ledCoords = objectPoints[i];
        const auto &imgCoords = imagePoints[i];

        RCLCPP_INFO(logger_, "LED {%.3f, %.3f, %.3f} <---> DET {%.3f, %.3f}", ledCoords.x, ledCoords.y, ledCoords.z,
                    imgCoords.x, imgCoords.y);
    }

    // carry out pose estimation from correspondences
    cv::Mat rvec, tvec;
    std::optional<PnpPose> result = std::nullopt;
    if (objectPoints.size() >= 4)
    {
        bool pnpSuccess = cv::solvePnP(objectPoints, imagePoints, intrinsicMatrixK_, distortionMatrix_, rvec, tvec,
                                       false, cv::SOLVEPNP_EPNP);

        if (pnpSuccess)
        {
            // refine pose as suggested in the paper
            cv::solvePnPRefineLM(objectPoints, imagePoints, intrinsicMatrixK_, distortionMatrix_, rvec, tvec);
            result = PnpPose{rvec, tvec};
        }
    }

    return result;
}

double FaesslerLedMotionEstimator::calculateReprojectionError(const cv::Mat &rvec, const cv::Mat &tvec,
                                                              const Correspondences &correspondences,
                                                              const std::vector<Point2f> &detections) const
{
    std::vector<Point3f> objectPoints;
    std::vector<Point2f> imagePoints;
    getPointsFromCorrespondences(correspondences, detections, objectPoints, imagePoints);

    std::vector<Point2f> projectedPoints;
    cv::projectPoints(objectPoints, rvec, tvec, intrinsicMatrixK_, distortionMatrix_, projectedPoints);

    double totalError = 0.0;
    for (size_t i = 0; i < projectedPoints.size(); i++)
    {
        // euclidean distance
        double err = cv::norm(projectedPoints[i] - imagePoints[i]);

        // squared error
        totalError += err * err;
    }

    double meanReprojectionError = std::sqrt(totalError / detections.size());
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
            cv::arrowedLine(videoFrame, prevDetections[i], nextPoints[i], cv::Scalar(0, 0, 255), 2);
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

void FaesslerLedMotionEstimator::getPointsFromCorrespondences(const Correspondences &correspondences,
                                                              const std::vector<Point2f> detections,
                                                              std::vector<Point3f> &objectPoints,
                                                              std::vector<Point2f> &imagePoints) const
{
    objectPoints.clear();
    imagePoints.clear();

    for (const auto &correspondence : correspondences)
    {
        const cv::Point3f &worldCoord = ledWorldCoords_[correspondence.objectPointIndex];
        const cv::Point2f &detectionCoord = detections[correspondence.imagePointIndex];

        //     RCLCPP_INFO(logger_, "LED[%zu]: {%f, %f, %f} <----> Detection[%zu]: {%f, %f}",
        //     correspondence.objectPointIndex,
        //                 worldCoord.x, worldCoord.y, worldCoord.z, correspondence.imagePointIndex, detectionCoord.x,
        //                 detectionCoord.y);
        objectPoints.push_back(worldCoord);
        imagePoints.push_back(detectionCoord);
    }
}

const cv::Mat &FaesslerLedMotionEstimator::getTranslation() const { return translation_; }

const cv::Mat &FaesslerLedMotionEstimator::getRotation() const { return rotation_; }

const cv::Mat &FaesslerLedMotionEstimator::getTranslationDelta() const { return translationDelta_; }

const cv::Mat &FaesslerLedMotionEstimator::getRotationDelta() const { return rotationDelta_; }

FaesslerLedMotionEstimator::~FaesslerLedMotionEstimator() { cv::destroyAllWindows(); }
