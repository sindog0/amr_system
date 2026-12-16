#pragma once
#include <array>
#include <geometry_msgs/msg/pose.hpp>

namespace robot_manipulation
{
using Pose = geometry_msgs::msg::Pose;
using Targets = std::array<Pose, 4>;
struct GraspConfig
{
  double tool, height, approach, lift, retreat;
};
Targets generate_grasp(const Pose & carton, const GraspConfig & config);
double upright_yaw(const Pose & pose);
}
