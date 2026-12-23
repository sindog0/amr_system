#include "robot_task_executor/task.hpp"
#include <robot_interfaces/msg/fault_event.hpp>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav2_msgs/action/follow_path.hpp>

namespace robot_task_executor
{
Fault classify(const Task & task)
{
  using E = robot_interfaces::msg::FaultEvent;
  using Plan = nav2_msgs::action::ComputePathToPose::Result;
  using Follow = nav2_msgs::action::FollowPath::Result;
  const auto & d = task.detail;
  if (task.step == TaskStep::Navigate) {
    switch (task.nav_error_code) {
      case Plan::START_OCCUPIED: return {"NAV_007", "nav2", E::ERROR};
      case Plan::GOAL_OCCUPIED: return {"NAV_008", "nav2", E::ERROR};
      case Plan::TF_ERROR:
      case Follow::TF_ERROR: return {"PER_005", "nav2", E::ERROR};
      case Plan::TIMEOUT:
      case Follow::CONTROLLER_TIMED_OUT: return {"NAV_005", "nav2", E::ERROR};
      case Follow::FAILED_TO_MAKE_PROGRESS: return {"NAV_003", "nav2", E::ERROR};
      case Follow::NO_VALID_CONTROL: return {"NAV_002", "nav2", E::ERROR};
      case Plan::NO_VALID_PATH:
      case Plan::INVALID_PLANNER:
      case Plan::START_OUTSIDE_MAP:
      case Plan::GOAL_OUTSIDE_MAP: return {"NAV_001", "nav2", E::ERROR};
      default: return {d == "NAV2_REJECTED" ? "NAV_009" : "NAV_999", "nav2", E::ERROR};
    }
  }
  if (d == "PICK_SERVER_UNAVAILABLE" || d == "PICK_RESULT_MISSING" || d == "PICK_GOAL_REJECTED") {
    return {"SYS_003", "pick_server", E::ERROR};
  }
  if (task.step == TaskStep::Dock) {
    if (d == "TARGET_TAG_NOT_VISIBLE") {return {"DOCK_001", "tag_detector", E::ERROR};}
    if (d == "APRILTAG_LOST_AFTER_DOCKING") {return {"DOCK_002", "tag_detector", E::ERROR};}
    if (d == "APRILTAG_DOCK_ALIGNMENT_OUT_OF_TOLERANCE") {return {"DOCK_003", "docking", E::ERROR};}
    if (d == "APRILTAG_DOCK_TIMED_OUT") {return {"DOCK_004", "docking", E::ERROR};}
    if (d == "TAG_SELECTION_FAILED") {return {"DOCK_006", "tag_detector", E::ERROR};}
    if (d == "TAG_DETECTOR_UNAVAILABLE" || d == "APRILTAG_DOCK_SERVER_UNAVAILABLE") {
      return {"SYS_003", "docking", E::ERROR};
    }
    return {"DOCK_999", "docking", E::ERROR};
  }
  const auto has = [&](const char * text) {return d.find(text) != std::string::npos;};
  if (d == "BASE_NOT_SETTLED" || d == "BASE_DRIFT" || has("BASE_OUTSIDE")) {
    return {"DOCK_003", "base", E::ERROR};
  }
  if (d == "BASE_MOVED_OR_STALE" || d == "STALE_JOINTS") {return {"SYS_004", "feedback", E::CRITICAL};}
  if (d == "VISION_TIMEOUT") {return {"PER_007", "perception", E::ERROR};}
  if (d == "LOCALIZER_UNAVAILABLE") {return {"SYS_003", "carton_localizer", E::ERROR};}
  if (d == "LEVEL_SELECTION_FAILED" || has("CARTON_NOT_ON")) {return {"PER_008", "perception", E::ERROR};}
  if (d == "CARTON_DID_NOT_LIFT") {return {"GRIP_001", "gripper", E::ERROR};}
  if (d == "GRIP_LOST_UNVERIFIED" || d == "CARTON_DID_NOT_FOLLOW_RETREAT") {
    return {"GRIP_004", "gripper", E::CRITICAL};
  }
  if (d == "GRASP_UNVERIFIED" || d == "GRIPPER_UNSTABLE") {return {"GRIP_005", "gripper", E::ERROR};}
  if (d == "GRIPPER_ALREADY_HOLDING") {return {"GRIP_006", "gripper", E::ERROR};}
  if (has("UNAVAILABLE") || has("CANCEL_UNCONFIRMED")) {return {"SYS_007", "controller", E::CRITICAL};}
  if (has("GRIPPER") || task.pick_step == "GRASP" || task.pick_step == "OPEN_GRIPPER") {
    return {task.pick_step == "OPEN_GRIPPER" ? "GRIP_002" : "GRIP_003", "gripper", E::ERROR};
  }
  if (has("collision") || has("WRIST_WRAP_RISK")) {return {"ARM_003", "planner", E::ERROR};}
  if (has("MISMATCH")) {return {"ARM_004", "arm", E::CRITICAL};}
  if (has("TIMEOUT") || has("TIMED_OUT")) {return {"ARM_005", "arm", E::ERROR};}
  if (has("IK")) {return {"ARM_001", "planner", E::ERROR};}
  if (task.pick_step == "PLAN_GRASP" || has("PLAN_FAILED") || has("PATH_INCOMPLETE")) {
    return {"ARM_002", "planner", E::ERROR};
  }
  return {"ARM_999", "manipulation", E::ERROR};
}
}  // namespace robot_task_executor
