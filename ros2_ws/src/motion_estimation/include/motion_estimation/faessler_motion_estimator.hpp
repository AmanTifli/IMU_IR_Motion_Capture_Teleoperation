#pragma once
#include <cstddef>
#include <opencv2/core/types.hpp>
#include <opencv2/opencv.hpp>
#include <optional>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/time.hpp>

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

struct TrackingResult
{
    bool success = false;
    double reprojectionErr = 0;
    std::optional<cv::Mat> debugVideoFrame = std::nullopt;
    std::optional<cv::Mat> debugMaskFrame = std::nullopt;
};

struct FaesslerConfig
{
    double adaptiveTopFraction = 0.0;
    double adaptiveThresholdFactor = 0.0;
    float minContourAreaPx = 0.0f;
    float minCircularity = 0.0f;
    std::vector<cv::Point3f> ledCoords{};
    std::string calibrationParametersPath{};
};

struct ProfilingMetrics
{
    std::optional<rclcpp::Time> startUpdateTime;
    std::optional<rclcpp::Time> maskProcessingTime;
    std::optional<rclcpp::Time> getContoursTime;
    std::optional<rclcpp::Time> getCorrespondencesVelTime;
    std::optional<rclcpp::Time> getBruteForceCorrespondenceTime;
    std::optional<rclcpp::Time> afterCorrespondenceTime;
    std::optional<rclcpp::Time> solvePnpTime;
    std::optional<rclcpp::Time> endUpdateTime;
    bool useROI = false;
    bool useVel = false;
    bool useFaesslerCorr = false;
    bool pnpSuccess = false;
    size_t contoursThisUpdate = 0;   //< before filtering
    size_t detectionsThisUpdate = 0; //< after filtering
    double adaptiveThresholdVal = 0;

    void reset()
    {
        startUpdateTime = std::nullopt;
        maskProcessingTime = std::nullopt;
        getContoursTime = std::nullopt;
        getCorrespondencesVelTime = std::nullopt;
        getBruteForceCorrespondenceTime = std::nullopt;
        afterCorrespondenceTime = std::nullopt;
        solvePnpTime = std::nullopt;
        endUpdateTime = std::nullopt;

        // Reset flags
        useROI = false;
        useVel = false;
        useFaesslerCorr = false;
        pnpSuccess = false;

        // Reset counters
        contoursThisUpdate = 0;
        detectionsThisUpdate = 0;

        // reset values
        adaptiveThresholdVal = 0;
    }
};

// aliases
using Contour = std::vector<cv::Point>;
using Contours = std::vector<Contour>;
using Point2f = cv::Point2f;
using Point3f = cv::Point3f;
using Correspondences = std::vector<LedCorrespondence>;
using Indices = std::vector<size_t>;
using Histogram = std::vector<Indices>;

struct ContourResult
{
    Contour contour;
    cv::Point2f centroid;
};
using ContourResults = std::vector<ContourResult>;

struct SplitContours
{
    Contours contours;
    std::vector<cv::Point2f> centroids;
};

class FaesslerLedMotionEstimator
{
  private:
    // constants
    const size_t MIN_NUMBER_DETECTIONS = 4;

    // detection variables
    float lowestReprojectionError_ = std::numeric_limits<float>::infinity();
    float minimumContourArea_;
    cv::Mat intrinsicMatrixK_;
    cv::Mat distortionMatrix_;
    std::vector<Led3dCombo> ledWorldCoordsPermutations_;
    const float MIN_VOTE_LIMIT_FACTOR = 0.5f;
    size_t minimumHistogramVoteLimit_;
    const FaesslerConfig config_;
    size_t lastNumberDetections_ = 0;
    rclcpp::Time lastAdaptiveThresholdUpdate_;
    double lastAdaptiveThreshold_ = std::numeric_limits<double>::infinity();

    // faessler paper
    const float CORRESPONDANCE_THRESHOLD = 7.0f;
    const float SQUARED_CORRESPONDANCE_THRESHOLD = CORRESPONDANCE_THRESHOLD * CORRESPONDANCE_THRESHOLD;

    // velocity prediction variables
    std::vector<LedCorrespondence> prevCorrespondences_;
    cv::Mat prevVideoFrame_;
    std::vector<Point2f> prevDetections_;     //< detections from last frame
    std::vector<Point2f> prevPrevDetections_; //< detections from two frames ago
    const float VELOCITY_EUCLIDEAN_DISTANCE_LIMIT = 15.0f;
    rclcpp::Time prevTime_;
    rclcpp::Time prevPrevTime_;
    const float LK_MAXIMUM_PROJECTION_ERROR = 8.0f; //< if reprojection error last time was too high recalculate
    float lastReprojectionError_ = std::numeric_limits<float>::infinity();

    // pose estimation
    cv::Mat translation_ = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat rotation_ = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat translationDelta_;
    cv::Mat rotationDelta_;

    // logging
    const rclcpp::Logger logger_;

    // performance metrics
    const rclcpp::Clock::SharedPtr clock_;
    ProfilingMetrics profilingMetrics_;

    // contour debugging
    std::vector<Contour> preFilterContours_;
    std::vector<Contour> postFilterContours_;
    std::optional<cv::Point2f> contourMean_ = std::nullopt;

  public:
    FaesslerLedMotionEstimator(const FaesslerConfig config, rclcpp::Logger logger);
    ~FaesslerLedMotionEstimator();
    TrackingResult update(const cv::Mat &videoFrame, bool debugVisualizeEnable);
    const cv::Mat &getTranslation() const;
    const cv::Mat &getRotation() const;
    const cv::Mat &getTranslationDelta() const;
    const cv::Mat &getRotationDelta() const;
    const ProfilingMetrics &getProfilingMetrics() const { return profilingMetrics_; }

  private:
    void loadCalibrationMatrices();
    void initialize();
    cv::Mat getBoundsMask(const cv::Mat &hsvFrame);
    double computeCachedAdaptiveThreshold(const cv::Mat &grayFrame, double minThresh, double maxThresh);

    ContourResults computeContourResults(const Contours &contours);
    void filterContourResults(ContourResults &results);
    Contours extractRoiContours(const cv::Mat &mask, const std::vector<cv::Point2f> &prev, int roiSize);
    ContourResults getContours(const cv::Mat &videoFrame, const cv::Mat &mask, int roiSize);

    std::vector<Point2f> calculateContourCentroids(std::vector<Contour> contours);
    double calculateReprojectionError(const cv::Mat &rvec, const cv::Mat &tvec, const Correspondences &correspondences,
                                      const std::vector<Point2f> &detections) const;

    void drawDetectedContours(const std::vector<Contour> &contours, cv::Mat videoFrame, const cv::Scalar &color,
                              bool drawStats = false) const;
    void drawOpticalFlow(const cv::Mat &videoFrame, const std::vector<Point2f> &centroids,
                         const std::vector<Point2f> &nextPoints, const std::vector<uchar> &status);

    Correspondences getCorrespondencesBruteForce(const std::vector<Point2f> &detections) const;
    Correspondences selectBestHistogramMatches(const Histogram &histogram, const size_t numLEDs,
                                               const size_t numDetections) const;
    std::optional<PnpPose> solvePnPFromCorrespondences(const Correspondences &correspondences,
                                                       const std::vector<Point2f> &detections) const;
    void getPointsFromCorrespondences(const Correspondences &correspondences, const std::vector<Point2f> detections,
                                      std::vector<Point3f> &objectPoints, std::vector<Point2f> &imagePoints) const;

    std::vector<std::size_t> getMissingIndices(std::array<std::size_t, 3> usedIndices, size_t N) const;

    // velocity prediction like in the Faessler paper
    std::vector<cv::Point2f> predictVelocity(const rclcpp::Time &now);
    std::optional<Correspondences> getCorrespondencesVelocity(const std::vector<Point2f> &detections,
                                                              const rclcpp::Time &now);

    template <typename T, typename Container, typename IndexContainer>
    std::vector<T> extractVecByIndices(const Container &source, const IndexContainer &indices) const
    {
        std::vector<T> result;
        result.reserve(indices.size());
        for (size_t i = 0; i < indices.size(); ++i)
            result.push_back(static_cast<T>(source[indices[i]]));
        return result;
    }

    // only exists to avoid refactoring to much in the main update()
    // function since after the contours it relies on separate
    // contours and centroids.
    inline SplitContours splitContours(const ContourResults &results)
    {
        SplitContours out;
        out.contours.reserve(results.size());
        out.centroids.reserve(results.size());

        for (auto &r : results)
        {
            out.contours.push_back(r.contour);
            out.centroids.push_back(r.centroid);
        }
        return out;
    }
};
} // namespace teleop_tracking
