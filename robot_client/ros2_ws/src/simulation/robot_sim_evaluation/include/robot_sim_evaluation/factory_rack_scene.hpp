#pragma once

#include <memory>
#include <vector>

#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>

namespace robot_sim_evaluation
{

// Keep the rack geometry in the robot's planning frame while the base is parked.
class FactoryRackScene
{
public:
  explicit FactoryRackScene(const rclcpp::Node::SharedPtr & node);
  ~FactoryRackScene();
  FactoryRackScene(const FactoryRackScene &) = delete;
  FactoryRackScene & operator=(const FactoryRackScene &) = delete;

  void load();

private:
  void apply(const std::vector<moveit_msgs::msg::CollisionObject> & objects);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr client_;
  std::vector<moveit_msgs::msg::CollisionObject> racks_;
};

}  // namespace robot_sim_evaluation
