#pragma once

#include <functional>

#include "pick_executor.hpp"

namespace robot_task_client
{

PickResult pick_at_dock(
  const rclcpp::Node::SharedPtr & node, const std::string & object_id,
  const std::function<bool()> & canceled, const std::function<void()> & on_docked);

}  // namespace robot_task_client
