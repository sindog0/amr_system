#pragma once

#include <functional>

#include <rclcpp/rclcpp.hpp>
#include <string>

namespace robot_task_executor
{

enum class PickOutcome {Succeeded, Failed, Canceled};

struct PickResult
{
  PickOutcome outcome;
  std::string detail;
};

PickResult pick_at_dock(
  const rclcpp::Node::SharedPtr & node, const std::string & object_id,
  const std::function<bool()> & canceled, const std::function<void(const std::string &)> & progress);

}  // namespace robot_task_executor
