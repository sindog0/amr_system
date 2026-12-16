#pragma once
#include "robot_manipulation/rack_scene.hpp"
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <rclcpp/rclcpp.hpp>

namespace robot_manipulation
{
moveit_msgs::msg::DisplayTrajectory preview_plan(
  const rclcpp::Node::SharedPtr & node, const sensor_msgs::msg::JointState & joints,
  const Targets & goals, const std::vector<Box> & rack, const Box & carton, double grip);
}
