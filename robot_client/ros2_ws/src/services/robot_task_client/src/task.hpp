#pragma once

#include <cstdint>
#include <string>

namespace robot_task_client
{

enum class TaskPhase
{
  WaitingForStepAcceptance,
  Running,
  Canceling,
  Succeeded,
  Failed,
  Canceled,
};

enum class TaskType
{
  Navigate,
  NavigateAndPick,
};

enum class TaskStep
{
  Navigate,
  CheckDocking,
  Pick,
};

struct Task
{
  std::string id;
  TaskStep step;
  TaskPhase phase = TaskPhase::WaitingForStepAcceptance;
  float distance_remaining = -1.0F;
  std::uint16_t nav_error_code = 0;
  std::string detail{};
  TaskType type = TaskType::Navigate;
  std::string pick_target_id{};
};

}  // namespace robot_task_client
