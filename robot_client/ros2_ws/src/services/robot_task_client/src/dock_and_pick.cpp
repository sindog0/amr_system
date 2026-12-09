#include "dock_and_pick.hpp"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <thread>

#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>
#include <nav2_msgs/action/dock_robot.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace robot_task_client
{
namespace
{
using namespace std::chrono_literals;

struct FactoryPoses
{
  tf2::Transform world_from_base;
  tf2::Transform world_from_carton;
};

tf2::Transform from_gazebo(const gz::msgs::Pose & pose)
{
  return tf2::Transform(
    tf2::Quaternion(
      pose.orientation().x(), pose.orientation().y(), pose.orientation().z(),
      pose.orientation().w()).normalized(),
    tf2::Vector3(pose.position().x(), pose.position().y(), pose.position().z()));
}

class FactoryPoseReader
{
public:
  explicit FactoryPoseReader(const std::string & object_id)
  {
    auto callback = [state = state_, object_id](const gz::msgs::Pose_V & message) {
      const gz::msgs::Pose * base = nullptr;
      const gz::msgs::Pose * carton = nullptr;
      for (const auto & pose : message.pose()) {
        if (pose.name() == "wheeled_robot") {
          base = &pose;
        } else if (pose.name() == object_id) {
          carton = &pose;
        }
      }
      if (base && carton) {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->poses = FactoryPoses{from_gazebo(*base), from_gazebo(*carton)};
        ++state->sequence;
        state->changed.notify_all();
      }
    };
    const std::function<void(const gz::msgs::Pose_V &)> receive = callback;
    if (!transport_.Subscribe("/world/factory_map/pose/info", receive)) {
      throw std::runtime_error("FACTORY_POSE_SUBSCRIPTION_FAILED");
    }
  }

  FactoryPoses read()
  {
    std::unique_lock<std::mutex> lock(state_->mutex);
    const auto previous = state_->sequence;
    if (!state_->changed.wait_for(lock, 3s, [&] {return state_->sequence != previous;})) {
      throw std::runtime_error("GAZEBO_BASE_OR_CARTON_POSE_UNAVAILABLE");
    }
    return state_->poses;
  }

private:
  struct State
  {
    std::mutex mutex;
    std::condition_variable changed;
    std::size_t sequence = 0;
    FactoryPoses poses;
  };
  std::shared_ptr<State> state_ = std::make_shared<State>();
  gz::transport::Node transport_;
};

void load_description(const rclcpp::Node::SharedPtr & node, const std::string & name)
{
  if (node->has_parameter(name)) {
    return;
  }
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  auto subscriber = node->create_subscription<std_msgs::msg::String>(
    "/" + name, rclcpp::QoS(1).transient_local(),
    [](std_msgs::msg::String::ConstSharedPtr) {}, options);
  std_msgs::msg::String model;
  if (!rclcpp::wait_for_message(
      model, subscriber, node->get_node_base_interface()->get_context(), 3s) ||
    model.data.empty())
  {
    throw std::runtime_error("Missing /" + name + ". Start Gen3 Gazebo and MoveIt.");
  }
  node->declare_parameter(name, model.data);
}

bool run_visual_dock(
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

  Dock::Goal goal;
  goal.use_dock_id = true;
  goal.dock_id = "rack_b_pick";
  goal.navigate_to_staging_pose = false;
  RCLCPP_INFO(node->get_logger(), "Handing off to AprilTag docking at rack B");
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

geometry_msgs::msg::PoseStamped target_pose(
  const tf2::Transform & base_from_world, const tf2::Vector3 & world_position,
  const tf2::Quaternion & world_orientation)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "base_footprint";
  tf2::toMsg(base_from_world * tf2::Transform(world_orientation, world_position), pose.pose);
  return pose;
}
}  // namespace

PickResult pick_at_dock(
  const rclcpp::Node::SharedPtr & node, const std::string & object_id,
  const std::function<bool()> & canceled, const std::function<void()> & on_docked)
{
  try {
    load_description(node, "robot_description");
    load_description(node, "robot_description_semantic");
    FactoryPoseReader reader(object_id);
    const auto settled_pose = [&reader]() {
      const auto first = reader.read();
      std::this_thread::sleep_for(500ms);
      const auto second = reader.read();
      const auto drift = first.world_from_base.inverse() * second.world_from_base;
      if (drift.getOrigin().length() > 0.005 || drift.getRotation().getAngleShortestPath() > 0.02) {
        throw std::runtime_error("BASE_NOT_SETTLED");
      }
      return second;
    };
    const tf2::Vector3 forward(0.0, 1.0, 0.0);
    const tf2::Vector3 up(0.0, 0.0, 1.0);
    const auto is_in_range = [&forward](const FactoryPoses & poses) {
      const auto carton = poses.world_from_carton.getOrigin();
      const auto base = poses.world_from_base.getOrigin();
      const auto heading = poses.world_from_base.getBasis().getColumn(0);
      const double distance = (carton - base).dot(forward);
      return distance >= 0.64 && distance <= 1.04 &&
             std::abs(carton.x() - base.x()) <= 0.27 && heading.dot(forward) >= 0.95;
    };

    if (!run_visual_dock(node, canceled)) {
      return {PickOutcome::Canceled, PickStep::ValidateTarget, "PICK_CANCELED"};
    }
    verify_visual_alignment(node);
    const auto docked = settled_pose();
    if (std::abs(docked.world_from_carton.getOrigin().z() - 0.665) > 0.02) {
      throw std::runtime_error("CARTON_NOT_ON_PICK_SHELF");
    }
    if (!is_in_range(docked)) {
      const auto base = docked.world_from_base.getOrigin();
      RCLCPP_WARN(node->get_logger(), "Actual base position after visual docking: x=%.3f y=%.3f",
        base.x(), base.y());
      throw std::runtime_error("BASE_OUTSIDE_PICK_ENVELOPE_AFTER_DOCK_CORRECTION");
    }

    on_docked();
    const auto base_from_world = docked.world_from_base.inverse();
    const auto carton = docked.world_from_carton.getOrigin();
    // Rack B is approached from its south side. The tool +Z points into the
    // rack and the fingers close horizontally along world X.
    const tf2::Quaternion tool_rotation(0.0, std::sqrt(0.5), std::sqrt(0.5), 0.0);
    const double lift_m = 0.03;
    if (canceled()) {
      return {PickOutcome::Canceled, PickStep::ValidateTarget, "PICK_CANCELED"};
    }
    PickExecutor picker(node);
    auto attempt = [&](const tf2::Vector3 & center, double height_offset, double tool_offset) {
      const auto grasp = center - tool_offset * forward + height_offset * up;
      const PickTarget target{
        object_id,
        target_pose(base_from_world, grasp - 0.088 * forward, tool_rotation),
        target_pose(base_from_world, grasp, tool_rotation),
        target_pose(base_from_world, grasp - 0.118 * forward + lift_m * up, tool_rotation),
        lift_m
      };

      std::optional<tf2::Vector3> lifted;
      auto verify = [&](PickStep step) -> std::optional<std::string> {
        const auto carton_pose = reader.read().world_from_carton;
        const auto observed = carton_pose.getOrigin();
        if (step == PickStep::Lift) {
          const auto delta = observed - center;
          const auto vertical = carton_pose.getBasis().getRow(2);
          const double lowest_corner = observed.z() - 0.0275 * std::abs(vertical.x()) -
            0.045 * std::abs(vertical.y()) - 0.035 * std::abs(vertical.z());
          const double clearance = lowest_corner - 0.63;
          RCLCPP_INFO(node->get_logger(),
            "Carton lift displacement (m): %.3f %.3f %.3f, shelf clearance %.3f",
            delta.x(), delta.y(), delta.z(), clearance);
          if (delta.z() < 0.006 || clearance < 0.004 ||
            std::hypot(delta.x(), delta.y()) > 0.05)
          {
            return "CARTON_DID_NOT_LIFT";
          }
          lifted = observed;
        } else if (!lifted || (observed - *lifted).dot(-forward) < 0.08 ||
          std::abs(observed.z() - lifted->z()) > 0.02 ||
          std::abs(observed.x() - lifted->x()) > 0.04)
        {
          return "CARTON_DID_NOT_FOLLOW_RETREAT";
        }
        return std::nullopt;
      };
      return picker.run(target, canceled, verify);
    };

    auto result = attempt(carton, 0.016, 0.124);
    const bool blocked_lift =
      result.detail.rfind("LIFT: CARTESIAN_PATH_INCOMPLETE", 0) == 0;
    if ((result.detail == "CARTON_DID_NOT_LIFT" || blocked_lift) && !canceled()) {
      std::this_thread::sleep_for(500ms);
      const auto retry = reader.read();
      const auto observed = retry.world_from_carton.getOrigin();
      const auto base_drift = docked.world_from_base.inverse() * retry.world_from_base;
      if (std::abs(observed.z() - carton.z()) < 0.012 &&
        (observed - carton).length() < 0.06 &&
        base_drift.getOrigin().length() < 0.005 &&
        base_drift.getRotation().getAngleShortestPath() < 0.02)
      {
        RCLCPP_INFO(node->get_logger(), "Carton is still on the shelf. Retrying with %s",
          blocked_lift ? "more shelf clearance" : "a lower grip");
        result = blocked_lift ? attempt(observed, 0.023, 0.136) :
          attempt(observed, 0.006, 0.124);
      }
    }
    return result;
  } catch (const std::exception & error) {
    return {PickOutcome::Failed, PickStep::ValidateTarget, error.what()};
  }
}
}  // namespace robot_task_client
