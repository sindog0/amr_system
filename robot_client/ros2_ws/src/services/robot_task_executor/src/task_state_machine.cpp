#include "robot_task_executor/task.hpp"

namespace robot_task_executor
{
bool advance(Task & task, TaskPhase next, const std::string & detail)
{
  using P = TaskPhase;
  bool allowed = false;
  switch (task.phase) {
    case P::Idle:
      allowed = next == P::Accepted;
      break;
    case P::Accepted:
      allowed = next == P::Running || next == P::Canceling || next == P::Failed;
      break;
    case P::Running:
      allowed = next == P::Running || next == P::Canceling || next == P::Failed ||
        next == P::Succeeded || next == P::Canceled;
      break;
    case P::Canceling:
      // A rejected cancel resumes navigation. A completed action may win the race.
      allowed = next == P::Running || next == P::Canceled || next == P::Failed ||
        next == P::Succeeded;
      break;
    default:
      break;
  }
  if (!allowed) {return false;}
  task.phase = next;
  task.detail = detail;
  task.fault = next == P::Failed ? classify(task) : Fault{};
  return true;
}

robot_interfaces::msg::TaskStatus to_status(const Task & t)
{
  robot_interfaces::msg::TaskStatus s;
  s.task_id = t.id;
  s.distance_remaining = t.distance_remaining;
  s.nav_error_code = t.nav_error_code;
  s.detail = t.detail;
  s.error_code = t.fault.code;
  s.severity = t.fault.severity;
  if (t.step == TaskStep::Navigate) {
    s.step = t.type == TaskType::Navigate ? "NAVIGATE" : "NAVIGATE_TO_RACK";
  } else {
    s.step = t.step == TaskStep::Dock ? "DOCK_TO_RACK" : t.pick_step;
  }
  using P = TaskPhase;
  switch (t.phase) {
    case P::Idle: s.lifecycle = "IDLE"; s.step.clear(); break;
    case P::Accepted: s.lifecycle = "ACCEPTED"; s.state = "WAITING_NAV_ACCEPT"; break;
    case P::Running:
      s.lifecycle = "RUNNING";
      s.state = t.step == TaskStep::Navigate ? "NAVIGATING" :
        t.step == TaskStep::Dock ? "DOCKING" : "PICKING";
      break;
    case P::Canceling: s.lifecycle = s.state = "CANCELING"; break;
    case P::Succeeded: s.lifecycle = s.state = "SUCCEEDED"; break;
    case P::Failed: s.lifecycle = s.state = "FAILED"; break;
    case P::Canceled: s.lifecycle = s.state = "CANCELED"; break;
  }
  return s;
}
}  // namespace robot_task_executor
