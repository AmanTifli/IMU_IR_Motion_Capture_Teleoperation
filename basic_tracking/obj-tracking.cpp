#include "opencv2/highgui.hpp"
#include "opencv2/opencv.hpp"
#include "opencv2/tracking.hpp"
#include <vector>

using Contour = std::vector<cv::Point>;

cv::Mat getBoundsMask(const cv::Mat hsv, const cv::Scalar &lower_bound,
                      const cv::Scalar &upper_bound) {
  cv::Mat mask;
  cv::inRange(hsv, lower_bound, upper_bound, mask);

  // clean the mask
  cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
  cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

  return mask;
}

std::vector<Contour> getContours(const cv::Mat &hsv, cv::Mat &mask) {
  std::vector<Contour> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  return contours;
}

int main() {

  // 0 opens default camera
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

    // Threshold the HSV image
    cv::Scalar lower_black(0, 0, 0);
    cv::Scalar upper_black(180, 255, 70);
    cv::Mat mask = getBoundsMask(hsv, lower_black, upper_black);

    // Find contours
    std::vector<Contour> contours = getContours(hsv, mask);

    double min_area = 0.01;
    for (size_t i = 0; i < contours.size(); i++) {
      double area = cv::contourArea(contours[i]);
      if (area > min_area) {
        cv::Point2f center;
        float radius;
        cv::minEnclosingCircle(contours[i], center, radius);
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

  // cleanup
  video.release();
  cv::destroyAllWindows();

  return 0;
}
