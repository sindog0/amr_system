#include "robot_pose_estimation/carton_geometry.hpp"
#include <gtest/gtest.h>
#include <cmath>

namespace
{
using carton::Point;
const carton::Geometry geometry{{0.38, -0.48, 0.638}, {1.25, 0.48, 0.86}, {0.055, 0.09, 0.07}};

std::vector<Point> front(double x, double y, double yaw)
{
  const Point normal(std::cos(yaw), std::sin(yaw), 0);
  const Point tangent(-normal[1], normal[0], 0);
  std::vector<Point> cloud;
  for (int i = -27; i <= 27; ++i) {
    for (int z = 630; z <= 700; ++z) {
      cloud.push_back(Point(x, y, z * 0.001) - normal * 0.045 + tangent * (i * 0.001));
    }
  }
  return cloud;
}

TEST(CartonGeometry, RecoversCenterFromRotatedPartialFace)
{
  const auto poses = geometry.detect(front(0.85, 0.14, 0.175));
  ASSERT_EQ(poses.size(), 1u);
  EXPECT_NEAR(poses[0].center[0], 0.85, 0.001);
  EXPECT_NEAR(poses[0].center[1], 0.14, 0.001);
  EXPECT_NEAR(poses[0].center[2], 0.665, 0.001);
  EXPECT_NEAR(poses[0].yaw, 0.175, 0.001);
}

TEST(CartonGeometry, RejectsShelfAndOutOfRange)
{
  auto points = front(1.5, 0, 0);
  for (int i = 0; i < 100; ++i) {
    points.emplace_back(0.8, i * 0.001, 0.63);
                                                                           }
  EXPECT_TRUE(geometry.detect(points).empty());
}

TEST(CartonGeometry, PreservesMultipleCandidates)
{
  auto points = front(0.82, 0.1, 0);
  const auto other = front(0.82, -0.1, -0.2);
  points.insert(points.end(), other.begin(), other.end());
  EXPECT_EQ(geometry.detect(points).size(), 2u);
}
}
