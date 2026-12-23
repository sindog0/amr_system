#pragma once

#include <cstdint>
#include <string>
#include <robot_interfaces/msg/task_status.hpp>

namespace robot_task_executor
{
enum class TaskPhase {Idle, Accepted, Running, Canceling, Succeeded, Failed, Canceled};
enum class TaskType {Navigate, NavigateAndPick};
enum class TaskStep {Navigate, Dock, Pick};

struct Fault
{
  std::string code;
  std::string source;
  uint8_t severity = 0;
};

struct Task
{
  std::string id;
  TaskStep step;
  TaskPhase phase = TaskPhase::Idle;
  float distance_remaining = -1.0F;
  std::uint16_t nav_error_code = 0;
  std::string detail{};
  TaskType type = TaskType::Navigate;
  std::string pick_target_id{};
  std::string pick_step{"DETECT_OBJECT"};
  Fault fault{};
};

Fault classify(const Task & task);
bool advance(Task & task, TaskPhase next, const std::string & detail = "");
robot_interfaces::msg::TaskStatus to_status(const Task & task);
}  // namespace robot_task_executor
