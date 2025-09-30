#include "motion_estimation/faessler_motion_estimator.hpp"
#include "motion_estimation/faessler_utils.hpp"
#include <array>
#include <cstddef>
#include <ctime>
#include <limits>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <optional>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>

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
static double ADAPTIVE_THRESHOLD_PERIOD_SECS = 1.0;

} // namespace

FaesslerLedMotionEstimator::FaesslerLedMotionEstimator(const FaesslerConfig config, rclcpp::Logger logger)
    : config_(config), logger_(logger), clock_(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME))
{
    initialize();
}

void FaesslerLedMotionEstimator::initialize()
{
    // initialize timestamp (avoids clock type error)
    lastAdaptiveThresholdUpdate_ = clock_->now();

    // camera calibration
    loadCalibrationMatrices();

    // determine the minimum number of votes for histogram voting
    minimumHistogramVoteLimit_ = static_cast<size_t>(
        MIN_VOTE_LIMIT_FACTOR * static_cast<float>(calculateCombinations(config_.ledCoords.size(), 3)));

    // calculate all possible permutations of LED coordinates
    std::vector<std::array<std::size_t, 3>> permutations = retrievePermutationsOfThreeIndices(config_.ledCoords.size());

    // find the unused LEDs in each permutation
    for (const auto &permutation : permutations)
    {
        std::vector<std::size_t> unusedPointsIndices = getMissingIndices(permutation, config_.ledCoords.size());
        ledWorldCoordsPermutations_.emplace_back(Led3dCombo{std::move(permutation), std::move(unusedPointsIndices)});
    }

    RCLCPP_INFO(logger_, "Generated %zu LED permutations:", ledWorldCoordsPermutations_.size());
    RCLCPP_INFO(logger_, "FaesslerLedMotionEstimator successfully initialized");
    RCLCPP_DEBUG(logger_, "Debug logs are on");
}

void FaesslerLedMotionEstimator::loadCalibrationMatrices()
{
    cv::FileStorage fs(config_.calibrationParametersPath, cv::FileStorage::READ);

    if (!fs.isOpened())
        throw std::runtime_error("Failed to open calibration file at: " + config_.calibrationParametersPath);

    fs["camera_matrix"] >> intrinsicMatrixK_;
    fs["distortion_coefficients"] >> distortionMatrix_;

    std::ostringstream k_stream;
    k_stream << intrinsicMatrixK_;

    std::ostringstream dist_stream;
    dist_stream << distortionMatrix_;

    RCLCPP_INFO(logger_, "Loaded Intrinsic Matrix K:\n%s", k_stream.str().c_str());
    RCLCPP_INFO(logger_, "Loaded Distortion Coefficients:\n%s", dist_stream.str().c_str());
}

double getContourBrightness(const cv::Mat &grayFrame, const Contour &contour)
{
    // Bounding box of contour
    cv::Rect bbox = cv::boundingRect(contour);

    // ROI in grayscale frame
    cv::Mat roiGray = grayFrame(bbox);

    // Mask for the contour (shift contour into ROI coords)
    cv::Mat roiMask = cv::Mat::zeros(bbox.size(), CV_8UC1);
    cv::drawContours(roiMask, std::vector<Contour>{contour}, -1, 255, cv::FILLED, 8, cv::noArray(), INT_MAX,
                     -bbox.tl());

    // Get maximum brightness inside the contour
    double minVal, maxVal;
    cv::minMaxLoc(roiGray, &minVal, &maxVal, nullptr, nullptr, roiMask);

    return maxVal;
}

// --- helper to calculate centroids for a list of contours ---
ContourResults FaesslerLedMotionEstimator::computeContourResults(const Contours &contours)
{
    ContourResults results;
    results.reserve(contours.size());

    for (const auto &contour : contours)
    {
        cv::Moments m = cv::moments(contour);
        if (m.m00 != 0)
        {
            // m.m00 = spatial moment (area)
            // m.m10 = sum of x-coordinates weighted by pixel intensity (1.0 in binary mask)
            // m.m01 = sum of y-coordinates weighted by pixel intensity
            // Centroid (x, y) = (m10 / m00, m01 / m00)
            cv::Point2f centroid(m.m10 / m.m00, m.m01 / m.m00);
            results.push_back({contour, centroid});
        }
    }

    return results;
}

// --- helper to filter contours by circularity and distance ---
void FaesslerLedMotionEstimator::filterContourResults(ContourResults &results)
{
    // --- Step 1: filter by circularity ---
    ContourResults circFiltered;

    for (auto &r : results)
    {
        double area = cv::contourArea(r.contour);
        double perimeter = cv::arcLength(r.contour, true);
        double circularity = 0.0;
        if (perimeter > 0.0)
        {
            circularity = 4.0 * CV_PI * area / (perimeter * perimeter);
        }

        if ((circularity >= config_.minCircularity) && (area > config_.minContourAreaPx))
        {
            circFiltered.push_back(std::move(r));
        }
        else
        {
            RCLCPP_DEBUG(logger_, "Rejected (circularity=%.3f)", circularity);
        }
    }

    if ((circFiltered.size() >= 2) && (lastReprojectionError_ < LK_MAXIMUM_PROJECTION_ERROR))
    {
        RCLCPP_INFO(logger_, "Doing distance filter. Last repr err: %f", lastReprojectionError_);
        // --- Step 2: filter by distance from mean of last good combination---
        const float maxDist = 300.0f; // TODO: make configurable
        ContourResults distFiltered;
        distFiltered.reserve(circFiltered.size());

        for (auto &r : circFiltered)
        {
            float distance = cv::norm(r.centroid - contourMean_);
            if (distance < maxDist)
            {
                distFiltered.push_back(std::move(r));
            }
            else
            {
                RCLCPP_DEBUG(logger_, "Rejected (dist=%.2f)", distance);
            }
        }

        results.swap(distFiltered);
    }
    else
    {
        results.swap(circFiltered);
    }
}

// --- helper to extract contours from ROI around a previous detection ---
Contours FaesslerLedMotionEstimator::extractRoiContours(const cv::Mat &mask,
                                                        const std::vector<cv::Point2f> &prevDetections, int roiSize)
{
    Contours contours;
    for (const auto &prev : prevDetections)
    {
        // build ROI rectangle around previous detection
        cv::Rect roi(std::max(0, static_cast<int>(prev.x - roiSize / 2.0f)),
                     std::max(0, static_cast<int>(prev.y - roiSize / 2.0f)), roiSize, roiSize);

        // clamp ROI so it doesn't go outside the image
        roi &= cv::Rect(0, 0, mask.cols, mask.rows);

        cv::Mat roiMask = mask(roi);
        Contours roiContours;
        cv::findContours(roiMask, roiContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        // shift coords back to global image space
        for (auto &c : roiContours)
        {
            for (auto &pt : c)
            {
                pt += cv::Point(roi.x, roi.y);
            }
        }

        contours.insert(contours.end(), roiContours.begin(), roiContours.end());
    }

    return contours;
}

ContourResults FaesslerLedMotionEstimator::getContours(const cv::Mat &videoFrame, const cv::Mat &mask, int roiSize = 60)
{
    // Contours contours;

    ContourResults contourResults;
    bool usedRoi = true;
    bool lowReprojectionError = (lastReprojectionError_ < LK_MAXIMUM_PROJECTION_ERROR);

    preFilterContours_.clear();
    postFilterContours_.clear();

    // --- search in ROI first ---
    if (lowReprojectionError)
    {
        Contours roiContours;

        if (prevDetections_.size() == MAX_TRACKED_POINTS)
        {
            roiContours = extractRoiContours(mask, prevDetections_, roiSize);
            contourResults = computeContourResults(roiContours);

            profilingMetrics_.contoursThisUpdate = roiContours.size();
        }
        else // look for more!
        {
            roiContours = extractRoiContours(mask, prevDetections_, roiSize);
            ContourResults roiResults = computeContourResults(roiContours);
            contourResults.insert(contourResults.end(), roiResults.begin(), roiResults.end());

            // do global search
            Contours extraContours;
            cv::findContours(mask, extraContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
            ContourResults extraResults = computeContourResults(extraContours);

            // DEBUG
            for (auto &c : extraContours)
            {
                preFilterContours_.push_back(c);
            }

            filterContourResults(extraResults);

            // DEBUG
            for (const auto &r : contourResults)
            {
                postFilterContours_.push_back(r.contour);
            }

            // deduplicate contours
            for (const auto &extra : extraResults)
            {
                bool isDuplicate = false;
                for (const auto &roi : roiResults)
                {
                    if (cv::norm(extra.centroid - roi.centroid) < 5.0f)
                    {
                        isDuplicate = true;
                        break;
                    }
                }

                if (!isDuplicate)
                {
                    contourResults.push_back(extra);
                }
            }
        }

        profilingMetrics_.contoursThisUpdate = contourResults.size();
    }

    // if high reproj error OR after ROI we dont have enough, do global search
    if (contourResults.size() < MIN_NUMBER_DETECTIONS)
    {
        usedRoi = false;
        contourResults.clear(); // clean start

        Contours contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        profilingMetrics_.contoursThisUpdate = contours.size();

        // DEBUG
        for (auto &c : contours)
        {
            preFilterContours_.push_back(c);
        }

        contourResults = computeContourResults(contours);
        filterContourResults(contourResults);

        // DEBUG
        for (const auto &r : contourResults)
        {
            postFilterContours_.push_back(r.contour);
        }
    }

    profilingMetrics_.useROI = usedRoi;

    // if empty then no valid contours
    if (contourResults.empty())
    {
        return contourResults;
    }

    // --- Get brightest contours ---
    // Convert mask to grayscale intensity (same size as original input)
    cv::Mat grayFrame;
    cv::cvtColor(videoFrame, grayFrame, cv::COLOR_BGR2GRAY);

    // Sort contours by mean brightness inside contour
    std::sort(contourResults.begin(), contourResults.end(), [&](const ContourResult &a, const ContourResult &b)
              { return getContourBrightness(grayFrame, a.contour) > getContourBrightness(grayFrame, b.contour); });

    // get the top MAX_TRACKED_POINTS
    if (contourResults.size() > MAX_TRACKED_POINTS)
    {
        contourResults.resize(MAX_TRACKED_POINTS);
    }

    return contourResults;
}

TrackingResult FaesslerLedMotionEstimator::update(const cv::Mat &videoFrame, bool debugVisualizeEnable = false)
{
    // return value struct
    TrackingResult result;

    // struct for profiling metrics
    profilingMetrics_.reset();
    profilingMetrics_.startUpdateTime = clock_->now();

    // Convert the frame from BGR to HSV color space
    cv::Mat grayFrame;
    cv::cvtColor(videoFrame, grayFrame, cv::COLOR_BGR2GRAY); // if your camera delivers BGR

    cv::Mat mask = getBoundsMask(grayFrame);

    profilingMetrics_.maskProcessingTime = clock_->now();

    ContourResults contourResults = getContours(videoFrame, mask);
    auto splitResults = splitContours(contourResults); // for downstream
    const auto &contours = splitResults.contours;
    const auto &detections = splitResults.centroids;

    profilingMetrics_.detectionsThisUpdate = contourResults.size();
    profilingMetrics_.getContoursTime = clock_->now();

    // carry out algorithm from the Faessler paper
    if (contourResults.size() >= MIN_NUMBER_DETECTIONS)
    {
        std::optional<Correspondences> correspondences = std::nullopt;

        bool enoughVelocityData = !prevDetections_.empty() && !prevPrevDetections_.empty();
        bool lowReprojectionError = lastReprojectionError_ < LK_MAXIMUM_PROJECTION_ERROR;
        bool detectionCountChanged = contourResults.size() != prevDetections_.size();
        if (enoughVelocityData && lowReprojectionError && !detectionCountChanged)
        {
            // RCLCPP_INFO(logger_, "Attempting velocity prediction...");
            // First step: attempt correspondences from velocity predictions
            profilingMetrics_.useVel = true;
            correspondences = getCorrespondencesVelocity(detections, clock_->now());
            profilingMetrics_.getCorrespondencesVelTime = clock_->now();
        }

        // Second step: if velocity fails or this is the first time
        // we are running this algorithm then carry out brute force tracking
        if (!correspondences)
        {
            profilingMetrics_.useVel = false;
            profilingMetrics_.useFaesslerCorr = true;

            RCLCPP_WARN(logger_, "Using brute force correspondence");

            // brute force correspondence step
            correspondences = getCorrespondencesBruteForce(detections);
            profilingMetrics_.getBruteForceCorrespondenceTime = clock_->now();
        }
        profilingMetrics_.afterCorrespondenceTime = clock_->now();

        // save correspondences for the next step
        if (correspondences)
        {
            prevCorrespondences_ = *correspondences;

            // update for predictions
            prevPrevDetections_ = prevDetections_;
            prevPrevTime_ = prevTime_;
            prevDetections_ = detections;
            prevTime_ = clock_->now();

            // --- Step 2: filter by distance from mean of last good combination---
            contourMean_.x = 0;
            contourMean_.y = 0;
            for (auto &d : detections)
            {
                contourMean_ += d;
            }
            contourMean_ *= 1.0f / detections.size();
        }

        // save the video frame for Lucas-Kanade
        prevVideoFrame_ = videoFrame.clone();

        // carry out pose estimation
        const auto &pnpResult = solvePnPFromCorrespondences(*correspondences, detections);

        profilingMetrics_.solvePnpTime = clock_->now();

        if (pnpResult)
        {
            profilingMetrics_.pnpSuccess = true;
            const cv::Mat rvec = pnpResult->rvec;
            const cv::Mat tvec = pnpResult->tvec;

            double reprojectionErr = calculateReprojectionError(rvec, tvec, *correspondences, detections);

            RCLCPP_DEBUG(logger_, "Reprojection error: %f", reprojectionErr);

            if (reprojectionErr < lowestReprojectionError_)
            {
                lowestReprojectionError_ = reprojectionErr;
            }
            RCLCPP_DEBUG(logger_, "Lowest reprojection error: %f", lowestReprojectionError_);

            lastReprojectionError_ = reprojectionErr;

            translationDelta_ = translation_ - tvec;
            rotationDelta_ = rotation_ - rvec;

            translation_ = tvec.clone();
            rotation_ = rvec.clone();

            result.success = true;
            result.reprojectionErr = reprojectionErr;
            lastNumberDetections_ = contours.size();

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
                    cv::line(videoFrame, detections[detectionForLed0Idx], axesProjection[0], cv::Scalar(0, 0, 255),
                             2); // X
                    cv::line(videoFrame, detections[detectionForLed0Idx], axesProjection[1], cv::Scalar(0, 255, 0),
                             2); // Y
                    cv::line(videoFrame, detections[detectionForLed0Idx], axesProjection[2], cv::Scalar(255, 0, 0),
                             2); // Z
                }
            }
        }
        else
        {
            result.reprojectionErr = std::numeric_limits<float>::infinity();
            lastReprojectionError_ = std::numeric_limits<float>::infinity();
            profilingMetrics_.pnpSuccess = false;
            RCLCPP_WARN(logger_, "solvePnP failed!");
        }

        // Show the result
        if (debugVisualizeEnable)
        {
            drawDetectedContours(preFilterContours_, videoFrame, cv::Scalar(255, 0, 0));  // blue
            drawDetectedContours(postFilterContours_, videoFrame, cv::Scalar(0, 0, 255)); // red
            drawDetectedContours(contours, videoFrame, cv::Scalar(0, 255, 0));            // green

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

            // draw contour ce // Circle parameters
            int radius = 5;
            cv::Scalar color(0, 0, 255); // Red in BGR
            int thickness = -1;          // -1 fills the circle

            // center of mass of contours
            cv::circle(videoFrame, contourMean_, radius, color, thickness);
        }
    }
    else
    {
        result.reprojectionErr = std::numeric_limits<float>::infinity();
        lastReprojectionError_ = std::numeric_limits<float>::infinity();
        RCLCPP_WARN(logger_, "Not enough contours! Detected: %zu", contourResults.size());
    }

    if (debugVisualizeEnable)
    {
        drawDetectedContours(preFilterContours_, videoFrame, cv::Scalar(255, 0, 0));  // blue
        drawDetectedContours(postFilterContours_, videoFrame, cv::Scalar(0, 0, 255)); // red
        drawDetectedContours(contours, videoFrame, cv::Scalar(0, 255, 0), true);      // green
        result.debugVideoFrame = videoFrame.clone();
        result.debugMaskFrame = mask.clone();
    }

    profilingMetrics_.endUpdateTime = clock_->now();

    return result;
}

std::vector<cv::Point2f> FaesslerLedMotionEstimator::predictVelocity(const rclcpp::Time &now)
{
    RCLCPP_DEBUG(logger_, "Predicting contours using constant-velocity model");

    std::vector<cv::Point2f> predictedPoints;

    double dtPrev = (prevTime_ - prevPrevTime_).seconds(); // last timestep
    double dtCurrent = (now - prevTime_).seconds();        // current timestep

    if (dtPrev <= 0.0)
    {
        return prevDetections_; // fallback: no prediction possible
    }

    // Predict each LED position
    for (size_t i = 0; i < prevDetections_.size(); ++i)
    {
        cv::Point2f velocity = (prevDetections_[i] - prevPrevDetections_[i]) / static_cast<float>(dtPrev);

        if (cv::norm(velocity) < 2.0f)
        { // ignore tiny jitter
            velocity = cv::Point2f(0, 0);
        }

        cv::Point2f prediction = prevDetections_[i] + velocity * static_cast<float>(dtCurrent);
        predictedPoints.push_back(prediction);
    }

    return predictedPoints;
}

std::optional<Correspondences>
FaesslerLedMotionEstimator::getCorrespondencesVelocity(const std::vector<Point2f> &detections, const rclcpp::Time &now)
{
    bool velocityOk = false;

    // Only attempt if number of detections matches history
    if ((prevDetections_.size() == detections.size()) && (prevDetections_.size() == prevPrevDetections_.size()) &&
        !prevDetections_.empty() && !prevPrevDetections_.empty())
    {
        // Predict positions using constant-velocity model
        std::vector<Point2f> predictedDetections = predictVelocity(now);
        velocityOk = true;

        // Validate predictions against current detections
        for (size_t i = 0; i < predictedDetections.size(); ++i)
        {
            float distance = cv::norm(detections[i] - predictedDetections[i]);
            if (distance > VELOCITY_EUCLIDEAN_DISTANCE_LIMIT)
            {
                RCLCPP_DEBUG(logger_, "Velocity prediction too far away (%.2f px)!", distance);
                velocityOk = false;
                break;
            }
        }

        if (velocityOk)
        {
            // Reuse the same correspondences as last frame
            return prevCorrespondences_;
        }
    }

    RCLCPP_DEBUG(logger_, "Velocity prediction OK: %d", velocityOk);
    return std::nullopt;
}

Correspondences FaesslerLedMotionEstimator::getCorrespondencesBruteForce(const std::vector<Point2f> &detections) const
{
    DEBUG_TVECS.clear();
    DEBUG_RVECS.clear();
    DEBUG_SUCCESSFUL_PROJECTION_COUNT = 0;
    DEBUG_SUCCESSFUL_PROJECTION_ERROR_TOTAL = 0;

    // RCLCPP_DEBUG(logger_, "======================================================="
    //                       "===============================================");
    // init histogram
    size_t numLEDs = config_.ledCoords.size();
    size_t numDetections = detections.size();
    Histogram histogram(numLEDs, Indices(numDetections, 0));

    // compute all combinations of detections
    std::vector<std::array<std::size_t, 3>> detectionCombosIndices =
        retrieveCombinationsOfThreeIndices(detections.size());

    // RCLCPP_DEBUG(logger_, "Generated %zu detection combinations:", detectionCombosIndices.size());

    // size_t debug_totalP3PCalls = 0;
    // size_t debug_successfulP3P = 0;
    // size_t debug_totalVotes = 0;

    // correspondence algorithm
    for (const std::array<std::size_t, 3> &detectionComboIndices : detectionCombosIndices)
    {
        for (const Led3dCombo &ledCoordsPermutation : ledWorldCoordsPermutations_)
        {
            const std::array<size_t, 3> &ledCoordsIndices = ledCoordsPermutation.combinationIndices;
            const Indices &unusedLedsIndices = ledCoordsPermutation.unusedIndices;

            // get points from indices
            const auto imagePoints = extractVecByIndices<Point2f>(detections, detectionComboIndices);
            const auto objectPoints = extractVecByIndices<Point3f>(config_.ledCoords, ledCoordsIndices);

            // ++debug_totalP3PCalls;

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
            // ++debug_successfulP3P;
            // RCLCPP_INFO(logger_, "P3P success: %zu pose(s) returned.",
            // rvecs.size());

            // each solution of P3P
            for (size_t i = 0; i < rvecs.size(); i++)
            {
                const cv::Mat &rvec = rvecs[i];
                const cv::Mat &tvec = tvecs[i];
                bool found = false;

                // project the unused LEDs to see if they "fit" the expected pattern
                for (const size_t &unusedLedIndex : unusedLedsIndices)
                {
                    // actually just one 3D point to one 2D point but opencv wants a
                    // vector
                    std::vector<Point3f> inputPoint = {config_.ledCoords[unusedLedIndex]};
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
                            // ++debug_totalVotes;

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

                    // debug_totalVotes += 3;
                }
            }
        }
    } // end for loop

    // RCLCPP_DEBUG(logger_, "Average reprojection error on success %f",
    //              DEBUG_SUCCESSFUL_PROJECTION_ERROR_TOTAL / DEBUG_SUCCESSFUL_PROJECTION_COUNT);
    //
    // RCLCPP_DEBUG(logger_, "Total P3P calls: %zu, successful: %zu, total votes: %zu", debug_totalP3PCalls,
    //              debug_successfulP3P, debug_totalVotes);
    //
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
                // RCLCPP_DEBUG(logger_,
                //              "Rejected match: LED[%zu] <--> Detection[%zu] with %zu "
                //              "votes (min = %zu)",
                //              ledIdx, detectionIdx, votes, minimumHistogramVoteLimit_);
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

    // for (size_t i = 0; i < objectPoints.size(); ++i)
    // {
    //     const auto &ledCoords = objectPoints[i];
    //     const auto &imgCoords = imagePoints[i];

    // RCLCPP_DEBUG(logger_, "LED {%.3f, %.3f, %.3f} <---> DET {%.3f, %.3f}", ledCoords.x, ledCoords.y, ledCoords.z,
    //              imgCoords.x, imgCoords.y);
    // }

    // carry out pose estimation from correspondences
    cv::Mat rvec, tvec;
    std::optional<PnpPose> result = std::nullopt;
    if (objectPoints.size() >= MIN_NUMBER_DETECTIONS)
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

double FaesslerLedMotionEstimator::computeCachedAdaptiveThreshold(const cv::Mat &grayFrame, double minThresh = 100.0,
                                                                  double maxThresh = 240.0)
{
    auto now = clock_->now();
    auto duration = (now - lastAdaptiveThresholdUpdate_).seconds();

    bool firstThresholdSet = lastAdaptiveThreshold_ != std::numeric_limits<double>::infinity();
    bool exceeded_duration = duration > ADAPTIVE_THRESHOLD_PERIOD_SECS;
    if (!firstThresholdSet || exceeded_duration)
    {
        // Flatten to 1D
        cv::Mat flat = grayFrame.reshape(1, 1);

        // Sort descending (brightest first)
        cv::Mat sorted;
        cv::sort(flat, sorted, cv::SORT_DESCENDING);

        // Take the mean of the top 0.1% brightest pixels
        int n = std::max(1, static_cast<int>(config_.adaptiveTopFraction * sorted.cols));
        cv::Mat topSlice = sorted.colRange(0, n);

        cv::Scalar meanVal = cv::mean(topSlice);
        double thresholdValue = meanVal[0] * config_.adaptiveThresholdFactor;

        // save values
        lastAdaptiveThresholdUpdate_ = now;
        lastAdaptiveThreshold_ = thresholdValue;

        return std::clamp(thresholdValue, minThresh, maxThresh);
    }
    else
    {
        return lastAdaptiveThreshold_;
    }
}

cv::Mat FaesslerLedMotionEstimator::getBoundsMask(const cv::Mat &grayFrame)
{
    cv::Mat mask;
    double threshold = computeCachedAdaptiveThreshold(grayFrame);
    cv::threshold(grayFrame, mask, threshold, 255.0, cv::THRESH_BINARY);
    profilingMetrics_.adaptiveThresholdVal = threshold;

    // Apply Gaussian blur before morphology
    // As done in the Faessler paper
    // Smooths contours and fewer false detections
    cv::GaussianBlur(mask, mask, cv::Size(5, 5), 2.0);

    // clean the mask
    cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);  // removes noise
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2); // fill holes

    return mask;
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
                // m.m10 = sum of x-coordinates weighted by pixel intensity (1.0 in
                // binary mask) m.m01 = sum of y-coordinates weighted by pixel intensity
                // Centroid (x, y) = (m10 / m00, m01 / m00)
                // Seen in the Faessler paper
                Point2f centroid(m.m10 / m.m00, m.m01 / m.m00);
                currentPoints.push_back(centroid);
            }
        }
    }

    return currentPoints;
}

// for (auto &r : results)
//         {
//             double area = cv::contourArea(r.contour);
//             double perimeter = cv::arcLength(r.contour, true);
//             double circularity = 0.0;
//             if (perimeter > 0.0)
//                 circularity = 4.0 * CV_PI * area / (perimeter * perimeter);
//
//             if ((circularity >= config_.minCircularity) && (area > config_.minContourAreaPx))
//             {
//                 circFiltered.push_back(std::move(r));
//             }
//             else
//             {
//                 RCLCPP_DEBUG(logger_, "Rejected (circularity=%.3f)", circularity);
//             }
//         }
//

void FaesslerLedMotionEstimator::drawDetectedContours(const std::vector<Contour> &contours, cv::Mat videoFrame,
                                                      const cv::Scalar &color, bool drawStats) const
{
    for (size_t i = 0; i < contours.size(); i++)
    {
        double area = cv::contourArea(contours[i]);
        if (area > minimumContourArea_)
        {
            if (drawStats)
            {
                double circularity = 0;
                double perimeter = cv::arcLength(contours[i], true);
                if (perimeter > 0.0)
                {
                    circularity = 4.0 * CV_PI * area / (perimeter * perimeter);
                }

                // Compute centroid using moments
                cv::Moments mu = cv::moments(contours[i]);
                if (mu.m00 != 0)
                {
                    cv::Point2f center(mu.m10 / mu.m00, mu.m01 / mu.m00);
                    center.y -= 25.0f; // move it a bit

                    // Format circularity to 2 decimals
                    std::string text = "Circ: " + cv::format("%.2f", circularity);

                    // Draw text at center
                    auto circColor = cv::Scalar(0, 0, 255);
                    cv::putText(videoFrame, text, center, cv::FONT_HERSHEY_SIMPLEX, 0.8, circColor, 1, cv::LINE_AA);
                }
            }

            // Draw the contour itself
            cv::drawContours(videoFrame, contours, static_cast<int>(i), color, 2);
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
            cv::arrowedLine(videoFrame, prevDetections_[i], nextPoints[i], cv::Scalar(0, 0, 255), 2);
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
        const cv::Point3f &worldCoord = config_.ledCoords[correspondence.objectPointIndex];
        const cv::Point2f &detectionCoord = detections[correspondence.imagePointIndex];

        objectPoints.push_back(worldCoord);
        imagePoints.push_back(detectionCoord);
    }
}

const cv::Mat &FaesslerLedMotionEstimator::getTranslation() const { return translation_; }

const cv::Mat &FaesslerLedMotionEstimator::getRotation() const { return rotation_; }

const cv::Mat &FaesslerLedMotionEstimator::getTranslationDelta() const { return translationDelta_; }

const cv::Mat &FaesslerLedMotionEstimator::getRotationDelta() const { return rotationDelta_; }

FaesslerLedMotionEstimator::~FaesslerLedMotionEstimator() { cv::destroyAllWindows(); }
