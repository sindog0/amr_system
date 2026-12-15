#pragma once
#include <opencv2/core.hpp>
#include <vector>

namespace carton
{
using Point = cv::Vec3d;
struct Detection {Point center; double yaw;};
struct Geometry
{
  Point lower, upper, size;
  size_t min_points = 40;
  std::vector<Detection> detect(const std::vector<Point> & points) const;
};
}
