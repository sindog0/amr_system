#include <gtest/gtest.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "robot_manipulation/rack_scene.hpp"

namespace robot_manipulation
{
const GraspConfig config{0.160, 0.016, 0.088, 0.030, 0.118};
Pose sample(double yaw)
{
  Pose p;
  p.position.x = 0.82;
  p.position.y = 0.1;
  p.position.z = 0.665;
  tf2::Quaternion q;
  q.setRPY(0, 0, yaw);
  p.orientation = tf2::toMsg(q);
  return p;
}

TEST(GraspGenerator, Reference)
{
  auto g = generate_grasp(sample(0), config);
  EXPECT_NEAR(g[0].position.x, 0.572, 1e-8);
  EXPECT_NEAR(g[1].position.x, 0.660, 1e-8);
  EXPECT_NEAR(g[1].position.z, 0.681, 1e-8);
  EXPECT_NEAR(g[2].position.z, 0.711, 1e-8);
  EXPECT_NEAR(g[3].position.x, 0.542, 1e-8);
}

TEST(GraspGenerator, ToolAndOffsetsFollowObject)
{
  for (double yaw : {-M_PI / 18, M_PI / 18}) {
    auto p = sample(yaw);
    p.position.x += 0.03;
    p.position.y -= 0.03;
    auto g = generate_grasp(p, config);
    tf2::Transform t;
    tf2::fromMsg(g[1], t);
    const auto forward = t.getBasis().getColumn(2);
    const auto close = t.getBasis().getColumn(0);
    EXPECT_NEAR(forward.x(), std::cos(yaw), 1e-8);
    EXPECT_NEAR(forward.y(), std::sin(yaw), 1e-8);
    EXPECT_NEAR(close.y(), std::cos(yaw), 1e-8);
    EXPECT_NEAR(g[1].position.x + forward.x() * config.tool, p.position.x, 1e-8);
    EXPECT_NEAR(g[3].position.y + forward.y() * (config.tool + config.retreat), p.position.y, 1e-8);
  }
}

TEST(GraspGenerator, RackTransformAndValidation)
{
  auto p = sample(M_PI / 2);
  auto boxes = rack_boxes(p, {0.284, 0.1, 0.6, 0.55, 2.4, 0.06});
  EXPECT_NEAR(boxes.at(0).pose.position.x, 0.72, 1e-8);
  EXPECT_NEAR(boxes.at(0).pose.position.y, 0.384, 1e-8);
  EXPECT_THROW(rack_boxes(p, {0.2}), std::invalid_argument);
  p.orientation.w = NAN;
  EXPECT_THROW(generate_grasp(p, config), std::invalid_argument);
}
}
