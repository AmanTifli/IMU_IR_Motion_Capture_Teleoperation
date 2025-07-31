#pragma once
#include "led_motion_estimator_interface.hpp"
#include <cstddef>
#include <opencv2/core/types.hpp>
#include <opencv2/opencv.hpp>
#include <optional>
#include <rclcpp/logger.hpp>

namespace teleop_tracking
{
struct Led3dCombo
{
    std::array<std::size_t, 3> combinationIndices;
    std::vector<std::size_t> unusedIndices;
};

struct LedCorrespondence
{
    size_t objectPointIndex;
    size_t imagePointIndex;
};

struct MatchVote
{
    size_t ledIdx;
    size_t detectionIdx;
    size_t votes;
};

struct PnpPose
{
    cv::Mat rvec;
    cv::Mat tvec;
};

// aliases
using Contour = std::vector<cv::Point>;
using Contours = std::vector<Contour>;
using Point2f = cv::Point2f;
using Point3f = cv::Point3f;
using Correspondences = std::vector<LedCorrespondence>;
using Indices = std::vector<size_t>;
using Histogram = std::vector<Indices>;

class FaesslerLedMotionEstimator : public ILedMotionEstimator
{
  private:
    // constants
    const size_t NUMBER_OF_LEDs = 5;

    // detection variables
    float lowestReprojectionError_ = std::numeric_limits<float>::infinity();
    cv::Scalar hsvLowerBound_;
    cv::Scalar hsvUpperBound_;
    float minimumContourArea_;
    cv::Mat intrinsicMatrixK_;
    cv::Mat distortionMatrix_;
    const std::vector<Point3f> ledWorldCoords_ = {
        {0.0f, 0.0f, 0.0f},      // top LED
        {-35.0f, 6.0f, -5.0f},   // middle row
        {17.0f, 19.0f, -12.0f},  // middle row
        {-28.0f, 30.0f, -17.0f}, // bottom row
        {40.0f, 40.0f, -22.0f},  // bottom row
    }; // coordinates in mm
    std::vector<Led3dCombo> ledWorldCoordsPermutations_;
    const float MIN_VOTE_LIMIT_FACTOR = 0.5f;
    size_t minimumHistogramVoteLimit_;

    // faessler paper
    const float CORRESPONDANCE_THRESHOLD = 7.0f;
    const float SQUARED_CORRESPONDANCE_THRESHOLD = CORRESPONDANCE_THRESHOLD * CORRESPONDANCE_THRESHOLD;

    // Lucas Kanade variables
    cv::Mat prevVideoFrame_;
    std::vector<Point2f> prevDetections;
    std::vector<LedCorrespondence> prevCorrespondences_;
    float lastReprojectionError_ = std::numeric_limits<float>::infinity();
    const float LK_EUCLIDEAN_DISTANCE_LIMIT =
        10.0f; //< if LK results are above limit, correspondence is calculated again
    const float LK_MAXIMUM_PROJECTION_ERROR =
        8.0f; //< if reprojection error last time was too high recalculate correspondences

    // pose estimation
    cv::Mat translation_ = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat rotation_ = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat translationDelta_;
    cv::Mat rotationDelta_;

    // logging
    const rclcpp::Logger logger_;

  public:
    FaesslerLedMotionEstimator(cv::Scalar hsvUpperBound, cv::Scalar hsvLowerBound, rclcpp::Logger logger);
    FaesslerLedMotionEstimator(cv::Scalar hsvUpperBound, cv::Scalar hsvLowerBound, float minimumContourArea,
                               rclcpp::Logger logger);
    ~FaesslerLedMotionEstimator();
    TrackingResult update(const cv::Mat &videoFrame, bool debugVisualizeEnable) override;
    const cv::Mat &getTranslation() const override;
    const cv::Mat &getRotation() const override;
    const cv::Mat &getTranslationDelta() const override;
    const cv::Mat &getRotationDelta() const override;

  private:
    void loadCalibrationMatrices();
    void initialize();
    cv::Mat getBoundsMask(const cv::Mat &hsvFrame);
    std::vector<Contour> getContours(const cv::Mat &mask, const unsigned long maximumContourCount);
    std::vector<Point2f> calculateContourCentroids(std::vector<Contour> contours);
    double calculateReprojectionError(const cv::Mat &rvec, const cv::Mat &tvec, const Correspondences &correspondences,
                                      const std::vector<Point2f> &detections) const;

    void drawDetectedContours(std::vector<Contour> &contours, cv::Mat videoFrame);
    void drawOpticalFlow(const cv::Mat &videoFrame, const std::vector<Point2f> &centroids,
                         const std::vector<Point2f> &nextPoints, const std::vector<uchar> &status);
    std::vector<Point2f> predictLucasKanade(const cv::Mat &videoFrame, const std::vector<Point2f> &detections);

    std::optional<Correspondences> getCorrespondencesLucasKanade(const cv::Mat &videoFrame,
                                                                 const std::vector<Point2f> &detections);
    Correspondences getCorrespondencesBruteForce(const std::vector<Point2f> &detections) const;
    Correspondences selectBestHistogramMatches(const Histogram &histogram, const size_t numLEDs,
                                               const size_t numDetections) const;
    std::optional<PnpPose> solvePnPFromCorrespondences(const Correspondences &correspondences,
                                                       const std::vector<Point2f> &detections) const;
    void getPointsFromCorrespondences(const Correspondences &correspondences, const std::vector<Point2f> detections,
                                      std::vector<Point3f> &objectPoints, std::vector<Point2f> &imagePoints) const;

    std::vector<std::size_t> getMissingIndices(std::array<std::size_t, 3> usedIndices, size_t N) const;

    template <typename T, typename Container, typename IndexContainer>
    std::vector<T> extractVecByIndices(const Container &source, const IndexContainer &indices) const
    {
        std::vector<T> result;
        result.reserve(indices.size());
        for (size_t i = 0; i < indices.size(); ++i)
            result.push_back(static_cast<T>(source[indices[i]]));
        return result;
    }
};
} // namespace teleop_tracking
