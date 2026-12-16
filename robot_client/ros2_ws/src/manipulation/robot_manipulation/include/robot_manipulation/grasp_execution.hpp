#pragma once
#include "robot_manipulation/grasp_planner.hpp"
#include <functional>

namespace robot_manipulation
{
using ArmPath = moveit_msgs::msg::RobotTrajectory;
struct GraspExecution
{
  std::function<double(const ArmPath &, const ArmPath &)> approach_and_close;
  std::function<void(const ArmPath &, const ArmPath &)> lift_and_retreat;
};

moveit_msgs::msg::DisplayTrajectory plan_grasp(
  const rclcpp::Node::SharedPtr & node, const sensor_msgs::msg::JointState & joints,
  const Targets & goals, const std::vector<Box> & rack, const Box & carton, double grip,
  const GraspExecution * execution);
}
