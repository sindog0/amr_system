#include "robot_pose_estimation/carton_geometry.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <random>
#include <opencv2/imgproc.hpp>

namespace carton
{
namespace
{
using Cloud = std::vector<Point>;

double quantile(std::vector<double> & values, double fraction)
{
  const double index = (values.size() - 1) * fraction;
  const size_t i = index;
  std::nth_element(values.begin(), values.begin() + i, values.end());
  if (index == i) {return values[i];}
  const double next = *std::min_element(values.begin() + i + 1, values.end());
  return values[i] + (next - values[i]) * (index - i);
}

std::optional<Detection> fit(const Cloud & points, const Point & size, size_t min_points)
{
  if (points.size() < min_points) {return {};}
  const double width = size[0], depth = size[1], height = size[2];
  for (int axis = 0; axis < 3; ++axis) {
    auto [lo, hi] = std::minmax_element(points.begin(), points.end(),
        [axis](auto a, auto b) {return a[axis] < b[axis];});
    const double limit = axis == 2 ? 1.15 * height : std::hypot(width, depth) + 0.01;
    if ((*hi)[axis] - (*lo)[axis] > limit) {return {};}
  }

  // RANSAC on the XY projection of the upright front face.
  std::mt19937 rng(42);
  std::uniform_int_distribution<size_t> index(0, points.size() - 1);
  Cloud face, candidate;
  for (int trial = 0; trial < 64; ++trial) {
    const Point a = points[index(rng)], d = points[index(rng)] - a;
    if (std::abs(d[1]) <= width * 0.3 || std::abs(d[0]) >= std::abs(d[1])) {continue;}
    const Point n = cv::normalize(Point(d[1], -d[0], 0));
    candidate.clear();
    for (const auto & p : points) {
      if (std::abs((p - a).dot(n)) < 0.0018) {candidate.push_back(p);}
    }
    if (candidate.size() > face.size()) {face.swap(candidate);}
  }
  if (face.size() < min_points || face.size() * 4 < points.size()) {return {};}

  std::vector<cv::Point2f> xy;
  for (auto p : face) {
    xy.emplace_back(p[0], p[1]);
  }
  cv::Vec4f line;
  cv::fitLine(xy, line, cv::DIST_L2, 0, 0.01, 0.01);
  Point normal(line[1], -line[0], 0);
  if (normal[0] < 0) {normal = -normal;}
  if (normal[0] < std::sqrt(0.5)) {return {};}
  const Point tangent(-normal[1], normal[0], 0);
  std::vector<double> lateral, along, z;
  for (auto p : face) {
    lateral.push_back(p.dot(tangent));
    along.push_back(p.dot(normal));
    z.push_back(p[2]);
  }
  const double lo = quantile(lateral, 0.01), hi = quantile(lateral, 0.99);
  const double bottom = quantile(z, 0.01), top = quantile(z, 0.99);
  if (hi - lo < 0.82 * width || hi - lo > 1.12 * width ||
    top - bottom < 0.70 * height || top - bottom > 1.10 * height) {return {};}
  const double front = quantile(along, 0.5);
  along.clear();
  z.clear();
  for (auto p : points) {
    along.push_back(p.dot(normal) - front);
    z.push_back(p[2]);
  }
  if (quantile(along, 0.01) < -0.005 || quantile(along, 0.99) > depth + 0.008) {return {};}
  Point center = normal * (front + depth / 2) + tangent * ((lo + hi) / 2);
  // The shelf cut hides the lower edge.
  center[2] = quantile(z, 0.99) - height / 2;
  return Detection{center, std::atan2(normal[1], normal[0])};
}
}

std::vector<Detection> Geometry::detect(const Cloud & points) const
{
  constexpr double cell = 0.004;
  cv::Mat1b grid(int((upper[0] - lower[0]) / cell) + 1,
    int((upper[1] - lower[1]) / cell) + 1, uchar(0));
  const auto pixel = [&](Point p) {
      return cv::Point(int((p[1] - lower[1]) / cell), int((p[0] - lower[0]) / cell));
    };
  Cloud cropped;
  for (auto p : points) {
    if (p[0] > lower[0] && p[0] < upper[0] && p[1] > lower[1] &&
      p[1] < upper[1] && p[2] > lower[2] && p[2] < upper[2])
    {
      cropped.push_back(p);
      grid(pixel(p)) = 1;
    }
  }
  if (cropped.size() < min_points) {return {};}
  cv::dilate(grid, grid, cv::Mat());
  cv::Mat1i labels;
  std::vector<Cloud> groups(cv::connectedComponents(grid, labels));
  for (auto p : cropped) {
    groups[labels(pixel(p))].push_back(p);
  }
  std::vector<Detection> result;
  for (const auto & group : groups) {
    if (auto pose = fit(group, size, min_points)) {result.push_back(*pose);}
  }
  return result;
}
}
