#include <robot_interfaces/pick_slot.hpp>
#include "robot_task_executor/dock_and_pick.hpp"

#include <chrono>
#include <cmath>
#include <future>
#include <stdexcept>

#include <nav2_msgs/action/dock_robot.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <robot_interfaces/action/pick_at_dock.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace robot_task_executor
{
namespace
{
using namespace std::chrono_literals;

bool run_visual_dock(
  const robot_interfaces::PickSlot & slot,
  const rclcpp::Node::SharedPtr & node, const std::function<bool()> & canceled)
{
  using Dock = nav2_msgs::action::DockRobot;
  auto client = rclcpp_action::create_client<Dock>(node, "/dock_robot");
  if (!client->wait_for_action_server(5s)) {
    throw std::runtime_error("APRILTAG_DOCK_SERVER_UNAVAILABLE");
  }
  if (canceled()) {
    return false;
  }

  auto detector = std::make_shared<rclcpp::AsyncParametersClient>(node, "/rack_tag_detector");
  if (!detector->wait_for_service(3s)) {throw std::runtime_error("TAG_DETECTOR_UNAVAILABLE");}
  auto selection = detector->set_parameters({rclcpp::Parameter("target_tag", slot.tag)});
  if (selection.wait_for(3s) != std::future_status::ready || !selection.get().at(0).successful) {
    throw std::runtime_error("TAG_SELECTION_FAILED");
  }
  geometry_msgs::msg::PoseStamped observed;
  rclcpp::SubscriptionOptions options;
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  options.callback_group = group;
  auto sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/rack_tags/tag_" + std::to_string(slot.tag) + "/reference_pose", 1,
    [](geometry_msgs::msg::PoseStamped::ConstSharedPtr) {}, options);
  if (!rclcpp::wait_for_message(observed, sub, node->get_node_base_interface()->get_context(), 5s))
  {
    throw std::runtime_error("TARGET_TAG_NOT_VISIBLE");
  }
  if (canceled()) {return false;}
  Dock::Goal goal;
  goal.use_dock_id = true;
  goal.dock_id = slot.dock;
  goal.navigate_to_staging_pose = false;
  RCLCPP_INFO(node->get_logger(), "Handing off to AprilTag docking at %s", slot.dock.c_str());
  auto acceptance = client->async_send_goal(goal);
  while (acceptance.wait_for(100ms) != std::future_status::ready) {
    if (!rclcpp::ok()) {
      return false;
    }
  }
  auto handle = acceptance.get();
  if (!handle) {
    throw std::runtime_error("APRILTAG_DOCK_REJECTED");
  }
  auto result = client->async_get_result(handle);
  const auto deadline = std::chrono::steady_clock::now() + 60s;
  bool timed_out = false;
  bool cancel_sent = false;
  while (result.wait_for(100ms) != std::future_status::ready) {
    if (!rclcpp::ok()) {
      return false;
    }
    if (!cancel_sent && (canceled() || std::chrono::steady_clock::now() >= deadline)) {
      timed_out = !canceled();
      client->async_cancel_goal(handle);
      cancel_sent = true;
    }
  }
  if (canceled()) {
    return false;
  }
  if (timed_out) {
    throw std::runtime_error("APRILTAG_DOCK_TIMED_OUT");
  }
  const auto response = result.get();
  if (response.code != rclcpp_action::ResultCode::SUCCEEDED ||
    !response.result || !response.result->success)
  {
    const auto detail = response.result ? response.result->error_msg : "missing result";
    const auto code = response.result ? response.result->error_code : 0;
    throw std::runtime_error(
      "APRILTAG_DOCK_FAILED (" + std::to_string(code) + "): " + detail);
  }
  return true;
}

void verify_visual_alignment(const rclcpp::Node::SharedPtr & node)
{
  tf2_ros::Buffer buffer(node->get_clock());
  tf2_ros::TransformListener listener(buffer);
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  auto subscription = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/rack_b/dock_pose", 10, [](geometry_msgs::msg::PoseStamped::ConstSharedPtr) {}, options);
  geometry_msgs::msg::PoseStamped target;
  if (!rclcpp::wait_for_message(
      target, subscription, node->get_node_base_interface()->get_context(), 2s))
  {
    throw std::runtime_error("APRILTAG_LOST_AFTER_DOCKING");
  }
  const auto base_from_odom = buffer.lookupTransform(
    "base_footprint", target.header.frame_id, tf2::TimePointZero, tf2::durationFromSec(2.0));
  geometry_msgs::msg::PoseStamped relative;
  tf2::doTransform(target, relative, base_from_odom);
  const auto & position = relative.pose.position;
  if (std::hypot(position.x, position.y) > 0.065 ||
    std::abs(tf2::getYaw(relative.pose.orientation)) > 0.15)
  {
    throw std::runtime_error("APRILTAG_DOCK_ALIGNMENT_OUT_OF_TOLERANCE");
  }
}

}  // namespace

PickResult pick_at_dock(
  const rclcpp::Node::SharedPtr & node, const std::string & object_id,
  const std::function<bool()> & canceled, const std::function<void(const std::string &)> & progress)
{
  using Pick = robot_interfaces::action::PickAtDock;
  using Client = rclcpp_action::Client<Pick>;
  auto client = rclcpp_action::create_client<Pick>(node, "/robot/manipulation/pick");
  if (!client->wait_for_action_server(5s)) {
    return {PickOutcome::Failed, "PICK_SERVER_UNAVAILABLE"};
  }
  if (!run_visual_dock(robot_interfaces::pick_slot(object_id), node, canceled)) {
    return {PickOutcome::Canceled, "PICK_CANCELED"};
  }
  verify_visual_alignment(node);
  if (canceled()) {
    return {PickOutcome::Canceled, "PICK_CANCELED"};
  }
  progress("DETECT_OBJECT");
  Pick::Goal goal;
  goal.object_id = object_id;
  Client::SendGoalOptions options;
  options.feedback_callback = [progress](auto, const auto & feedback) {
      if (!feedback->step.empty()) {progress(feedback->step);}
    };
  auto acceptance = client->async_send_goal(goal, options);
  while (acceptance.wait_for(100ms) != std::future_status::ready) {
    if (!rclcpp::ok()) {
      return {PickOutcome::Canceled, "ROS_SHUTDOWN"};
    }
  }
  auto handle = acceptance.get();
  if (!handle) {
    return {PickOutcome::Failed, "PICK_GOAL_REJECTED"};
  }
  auto future = client->async_get_result(handle);
  bool cancel_sent = false;
  while (future.wait_for(100ms) != std::future_status::ready) {
    if (!rclcpp::ok()) {
      return {PickOutcome::Canceled, "ROS_SHUTDOWN"};
    }
    if (canceled() && !cancel_sent) {
      client->async_cancel_goal(handle);
      cancel_sent = true;
    }
  }
  const auto result = future.get();
  if (!result.result) {
    return {PickOutcome::Failed, "PICK_RESULT_MISSING"};
  }
  if (!result.result->step.empty()) {progress(result.result->step);}
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    return {PickOutcome::Succeeded, result.result->detail};
  }
  return {result.code == rclcpp_action::ResultCode::CANCELED ?
    PickOutcome::Canceled : PickOutcome::Failed, result.result->detail};
}
}  // namespace robot_task_executor
