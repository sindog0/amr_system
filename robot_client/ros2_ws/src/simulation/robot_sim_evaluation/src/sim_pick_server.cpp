#include <robot_interfaces/pick_slot.hpp>
#include "robot_manipulation/pick_executor.hpp"
#include "robot_sim_evaluation/factory_rack_scene.hpp"
#include <robot_interfaces/action/pick_at_dock.hpp>
#include <future>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>

#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include <rclcpp/wait_for_message.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>


namespace robot_sim_evaluation
{
using namespace robot_manipulation;
namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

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
          state->received = Clock::now();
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

  // Require a new Gazebo sample after each interval, even if simulation pauses.
  std::optional<FactoryPoses> wait_until_settled(
    const rclcpp::Logger & logger, const std::function<bool()> & canceled)
  {
    constexpr auto interval = 500ms;
    constexpr int required = 2;
    const auto start = Clock::now();
    const auto deadline = start + 5s;
    auto next = start + interval;
    std::optional<FactoryPoses> previous;
    int stable = 0;
    while (!canceled() && rclcpp::ok()) {
      const auto now = Clock::now();
      if (now >= deadline) {
        std::lock_guard<std::mutex> lock(state_->mutex);
        if (next < deadline && state_->received < next) {
          throw std::runtime_error("GAZEBO_BASE_OR_CARTON_POSE_UNAVAILABLE");
        }
        throw std::runtime_error("BASE_NOT_SETTLED");
      }
      if (now < next) {
        std::this_thread::sleep_until(std::min(next, now + 50ms));
        continue;
      }
      std::unique_lock<std::mutex> lock(state_->mutex);
      if (!state_->changed.wait_until(lock, std::min(deadline, now + 50ms),
        [&] {return state_->received >= next;}))
      {
        continue;
      }
      const auto current = state_->poses;
      const auto received = state_->received;
      lock.unlock();
      if (received >= deadline) {
        break;
      }
      if (previous) {
        const auto drift = previous->world_from_base.inverse() * current.world_from_base;
        const double distance = drift.getOrigin().length();
        const double angle = drift.getRotation().getAngleShortestPath();
        stable = distance <= 0.005 && angle <= 0.02 ? stable + 1 : 0;
        RCLCPP_INFO(logger, "Base drift %.2f mm, %.4f rad, stable %d/%d",
          distance * 1000.0, angle, stable, required);
        if (stable >= required) {
          return current;
        }
      }
      previous = current;
      next = received + interval;
    }
    if (canceled() || !rclcpp::ok()) {
      return std::nullopt;
    }
    throw std::runtime_error("BASE_NOT_SETTLED");
  }

private:
  struct State
  {
    std::mutex mutex;
    std::condition_variable changed;
    std::size_t sequence = 0;
    Clock::time_point received{};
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

const char * step_name(PickStep step)
{
  switch (step) {
    case PickStep::ValidateTarget: return "DETECT_OBJECT";
    case PickStep::OpenGripper: return "OPEN_GRIPPER";
    case PickStep::MoveToPregrasp: return "PRE_GRASP";
    case PickStep::Approach: return "APPROACH";
    case PickStep::CloseGripper: return "GRASP";
    case PickStep::Lift: return "LIFT";
    case PickStep::Retreat: return "RETREAT";
    case PickStep::VerifyGrasp: return "VERIFY_GRASP";
  }
  return "PICK";
}

PickResult pick_at_dock(
  const rclcpp::Node::SharedPtr & node, const std::string & object_id,
  const std::function<bool()> & canceled, const std::function<void(PickStep)> & progress)
{
  try {
    load_description(node, "robot_description");
    load_description(node, "robot_description_semantic");
    FactoryPoseReader reader(object_id);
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

    const auto settled = reader.wait_until_settled(node->get_logger(), canceled);
    if (!settled || canceled()) {
      return {PickOutcome::Canceled, PickStep::ValidateTarget, "PICK_CANCELED"};
    }
    const auto & docked = *settled;
    if (std::abs(docked.world_from_carton.getOrigin().z() - robot_interfaces::pick_slot(object_id).center_height()) > 0.02) {
      throw std::runtime_error("CARTON_NOT_ON_PICK_SHELF");
    }
    if (!is_in_range(docked)) {
      const auto base = docked.world_from_base.getOrigin();
      RCLCPP_WARN(node->get_logger(), "Actual base position after visual docking: x=%.3f y=%.3f",
        base.x(), base.y());
      throw std::runtime_error("BASE_OUTSIDE_PICK_ENVELOPE_AFTER_DOCK_CORRECTION");
    }

    progress(PickStep::ValidateTarget);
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
        FactoryRackScene scene(node);
        scene.load();
        return picker.run(target, canceled, verify, progress);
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
// The executor owns action transitions. Only the blocking MoveIt calls run off-thread.
class SimPickServer : public rclcpp::Node
{
  using Pick = robot_interfaces::action::PickAtDock;
  using Handle = rclcpp_action::ServerGoalHandle<Pick>;

public:
  SimPickServer()
  : Node("sim_pick_server")
  {
    worker = std::make_shared<rclcpp::Node>("sim_pick_worker",
      rclcpp::NodeOptions().use_global_arguments(false).parameter_overrides(
          {get_parameter("use_sim_time")}));
    server_ = rclcpp_action::create_server<Pick>(
      this, "/robot/manipulation/pick",
      [this](const auto &, const auto & goal) {
        if (busy_ || goal->object_id.empty() || robot_interfaces::pick_slot(goal->object_id).object != goal->object_id) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        busy_ = true;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const auto &) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<Handle> & handle) {
        active_ = handle;
        future_ = std::async(std::launch::async, [node = worker, handle]() {
          return pick_at_dock(node, handle->get_goal()->object_id,
                 [handle]() {return !rclcpp::ok() || handle->is_canceling();},
                 [handle](PickStep step) {
                   auto feedback = std::make_shared<Pick::Feedback>();
                   feedback->step = step_name(step);
                   feedback->ready_to_pick = true;
                   handle->publish_feedback(feedback);
            });
        });
      });
    timer_ = create_wall_timer(50ms, [this]() {
          if (!future_.valid() || future_.wait_for(0s) != std::future_status::ready) {
            return;
          }
          auto result = std::make_shared<Pick::Result>();
          const auto pick = future_.get();
          result->detail = pick.detail;
          result->step = step_name(pick.step);
          if (active_->is_canceling()) {
            result->detail = "PICK_CANCELED";
            active_->canceled(result);
          } else if (pick.outcome == PickOutcome::Succeeded) {
            active_->succeed(result);
          } else {
            active_->abort(result);
          }
          active_.reset();
          busy_ = false;
    });
  }

  rclcpp::Node::SharedPtr worker;

private:
  bool busy_ = false;
  std::shared_ptr<Handle> active_;
  rclcpp_action::Server<Pick>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::future<PickResult> future_;
};
}  // namespace robot_sim_evaluation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_sim_evaluation::SimPickServer>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(node->worker);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
