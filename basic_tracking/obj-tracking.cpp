#include "opencv2/highgui.hpp"
#include "opencv2/opencv.hpp"
#include "opencv2/tracking.hpp"

int main() {

  // Create video capturing object
  // 0 opens default camera, otherwise filename as argument
  cv::VideoCapture video(0);

  // Check that video is opened
  if (!video.isOpened())
    return -1;

  cv::Mat frame;

  // Get video resolution
  int frameWidth = video.get(cv::CAP_PROP_FRAME_WIDTH);
  int frameHeigth = video.get(cv::CAP_PROP_FRAME_HEIGHT);

  while (video.read(frame)) {

    // Convert the frame from BGR to HSV color space
    cv::Mat hsv;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

    // Threshold the HSV image to get only white colors
    cv::Mat mask;
    cv::Scalar lower_white(0, 0, 200);    // Lower bound for white
    cv::Scalar upper_white(180, 40, 255); // Upper bound for white
    cv::inRange(hsv, lower_white, upper_white, mask);

    // clean the mask
    cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

    // Find contours
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL,
                     cv::CHAIN_APPROX_SIMPLE);

    // Find the largest contour
    int largest_area = 0;
    int largest_contour_index = -1;
    for (size_t i = 0; i < contours.size(); i++) {
      double area = cv::contourArea(contours[i]);
      if (area > largest_area) {
        largest_area = area;
        largest_contour_index = i;
      }
    }

    // Draw a circle around the detected white object
    if (largest_contour_index >= 0) {
      cv::Point2f center;
      float radius;
      cv::minEnclosingCircle(contours[largest_contour_index], center, radius);

      // Draw only if the radius is reasonable
      if (radius > 10) {
        cv::circle(frame, center, static_cast<int>(radius),
                   cv::Scalar(0, 255, 0), 2);
      }
    }

    // Show the result
    cv::imshow("Video feed", frame);
    cv::imshow("Mask", mask);

    // For breaking the loop
    if (cv::waitKey(25) >= 0)
      break;
  }

  video.release();

  cv::destroyAllWindows();

  return 0;
}
