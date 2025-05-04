#include "opencv2/highgui.hpp"
#include "opencv2/opencv.hpp"
#include "opencv2/tracking.hpp"
#include <opencv2/core/types.hpp>
#include <vector>

using Contour = std::vector<cv::Point>;
using Points2f = std::vector<cv::Point2f>;

const float MINIMUM_CONTOUR_AREA = 0.01f;

// creates a binary mask
cv::Mat getBoundsMask(const cv::Mat &hsv, const cv::Scalar &lower_bound, const cv::Scalar &upper_bound)
{
    cv::Mat mask;
    cv::inRange(hsv, lower_bound, upper_bound, mask);

    // clean the mask
    cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

    return mask;
}

// finds the contours that fulfill the given threshold
std::vector<Contour> getContours(const cv::Mat &hsv, cv::Mat &mask)
{
    std::vector<Contour> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    return contours;
}

// draws circles around detected contours
void drawDetectedContours(std::vector<Contour> &contours, cv::Mat &video_frame, const double min_area)
{
    for (size_t i = 0; i < contours.size(); i++)
    {
        double area = cv::contourArea(contours[i]);
        if (area > min_area)
        {
            cv::Point2f center;
            float radius;
            cv::minEnclosingCircle(contours[i], center, radius);
            cv::circle(video_frame, center, static_cast<int>(radius), cv::Scalar(0, 255, 0), 2);
        }
    }
}

Points2f calculateContourCentroids(std::vector<Contour> &contours, const double min_contour_area)
{
    Points2f currentPoints;
    for (const auto &contour : contours)
    {
        double area = cv::contourArea(contour);
        if (area > min_contour_area)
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

void drawOpticalFlow(const cv::Mat &video_frame, const Points2f &centroids, const Points2f &previous_points,
                     const Points2f &next_points, const std::vector<uchar> &status)
{
    // draw centroids of contours
    for (const auto &centroid : centroids)
    {
        cv::circle(video_frame, centroid, 3, cv::Scalar(255, 0, 0), -1);
    }

    // draw optical flow
    for (size_t i = 0; i < next_points.size(); ++i)
    {
        if (status[i])
        {
            cv::arrowedLine(video_frame, previous_points[i], next_points[i], cv::Scalar(0, 0, 255), 2);
        }
    }
}

int main()
{

    // 0 opens default camera
    cv::VideoCapture video(0);

    // Check that video is opened
    if (!video.isOpened())
        return -1;

    // raw video frame
    cv::Mat video_frame;

    // Lucas-Kanade variables
    cv::Mat previous_gray_frame;
    Points2f previous_points;

    while (video.read(video_frame))
    {

        // Convert the frame from BGR to HSV color space
        cv::Mat hsv_frame;
        cv::cvtColor(video_frame, hsv_frame, cv::COLOR_BGR2HSV);

        // find and process contours
        cv::Scalar lower_black(0, 0, 0);
        cv::Scalar upper_black(180, 255, 70);
        cv::Mat mask = getBoundsMask(hsv_frame, lower_black, upper_black);
        std::vector<Contour> contours = getContours(hsv_frame, mask);
        drawDetectedContours(contours, video_frame, MINIMUM_CONTOUR_AREA);

        // Lucas-Kanade optical flow
        cv::Mat gray_frame;
        cv::cvtColor(video_frame, gray_frame, cv::COLOR_BGR2GRAY);

        Points2f centroids = calculateContourCentroids(contours, MINIMUM_CONTOUR_AREA);
        if (!previous_points.empty())
        {
            std::vector<cv::Point2f> next_points;
            std::vector<uchar> status;
            std::vector<float> err;

            cv::calcOpticalFlowPyrLK(previous_gray_frame, gray_frame, previous_points, next_points, status, err);
            drawOpticalFlow(video_frame, centroids, previous_points, next_points, status);
        }
        previous_gray_frame = gray_frame.clone();
        previous_points = centroids;

        // Show the result
        cv::imshow("Video feed", video_frame);
        cv::imshow("Mask", mask);

        // waits for any key to break the loop
        if (cv::waitKey(25) >= 0)
            break;
    }

    // cleanup
    video.release();
    cv::destroyAllWindows();

    return 0;
}
