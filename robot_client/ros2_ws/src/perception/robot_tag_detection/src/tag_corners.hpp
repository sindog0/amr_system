#pragma once
#include <algorithm>
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

inline std::vector<cv::Point2d> rack_tag_corners(
  const cv::Mat & gray, const cv::Ptr<cv::aruco::Dictionary> & dictionary,
  const cv::Ptr<cv::aruco::DetectorParameters> & params, int tag_id = 12)
{
  std::vector<cv::Point2d> pixels;
  // A one-pixel bright seam can split the rendered tag border. Retry on
  // a separate smoothed image before upscaling small distant tags.
  for (int pass = 0; pass < 3; ++pass) {
    const int scale = pass == 2 ? 2 : 1;
    cv::Mat input;
    if (pass == 0) {
      input = gray;
    } else if (pass == 1) {
      cv::GaussianBlur(gray, input, cv::Size(3, 3), 0);
    } else {
      cv::resize(gray, input, {}, scale, scale);
    }
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    cv::aruco::detectMarkers(input, dictionary, corners, ids, params);
    auto it = std::find(ids.begin(), ids.end(), tag_id);
    if (it == ids.end()) {continue;}
    if (std::count(it, ids.end(), tag_id) != 1) {return {};}
    for (auto p : corners[it - ids.begin()]) {pixels.emplace_back(p.x / scale, p.y / scale);}
    break;
  }
  return pixels;
}
