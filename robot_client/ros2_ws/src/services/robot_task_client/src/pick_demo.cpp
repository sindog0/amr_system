#include "pick_executor.hpp"

robot_task_client::PickExecutor picker(node);
const auto result = picker.run(target);

if (result.outcome == robot_task_client::PickOutcome::Failed) {
  RCLCPP_ERROR(node->get_logger(), "Pick failed: %s", result.detail.c_str());
} else if (result.outcome == robot_task_client::PickOutcome::Unverified) {
  RCLCPP_WARN(node->get_logger(), "Motion finished; grasp has not been verified");
} else {
  RCLCPP_INFO(node->get_logger(), "Pick verified");
}