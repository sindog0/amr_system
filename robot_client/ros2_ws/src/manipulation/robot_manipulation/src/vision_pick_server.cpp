#include <robot_interfaces/pick_slot.hpp>
#include "robot_manipulation/grasp_execution.hpp"
#include <control_msgs/action/gripper_command.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp/parameter_client.hpp>
#include <robot_interfaces/action/pick_at_dock.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>
#include <cmath>
#include <future>
#include <mutex>
#include <thread>

namespace robot_manipulation
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Pick = robot_interfaces::action::PickAtDock;
using Handle = rclcpp_action::ServerGoalHandle<Pick>;
using Arm = moveit_msgs::action::ExecuteTrajectory;
using Hand = control_msgs::action::GripperCommand;
using Odom = nav_msgs::msg::Odometry;
using Stamped = geometry_msgs::msg::PoseStamped;
using Joints = sensor_msgs::msg::JointState;
constexpr auto finger = "gen3_robotiq_85_left_knuckle_joint";

double position(const Joints & j, const std::string & name)
{
  auto it = std::find(j.name.begin(), j.name.end(), name);
  if (it == j.name.end()) {throw std::runtime_error("Missing joint " + name);}
  const double v = j.position.at(it - j.name.begin());
  if (!std::isfinite(v)) {throw std::runtime_error("Invalid joint " + name);}
  return v;
}

class VisionPickServer : public rclcpp::Node
{
public:
  VisionPickServer()
  : Node("vision_pick_server",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    config_ = {value("tool_offset"), value("height_offset"), value("approach"),
      value("lift"), value("retreat")};
    grip_ = value("grip_rad");
    rows_ = get_parameter("rack_boxes").as_double_array();
    const auto dims = get_parameter("carton_depth_width_height").as_double_array();
    if (dims.size() != 3 || !(grip_ > 0.05 && grip_ < 0.74)) {
      throw std::invalid_argument("Bad grasp configuration");
    }
    for (size_t i = 0; i < 3; ++i) {
      if (!std::isfinite(dims[i]) || dims[i] <= 0) {
        throw std::invalid_argument("Invalid dimensions");
      }
      dims_[i] = dims[i];
    }
    arm_ = rclcpp_action::create_client<Arm>(this, "/execute_trajectory");
    hand_ = rclcpp_action::create_client<Hand>(this, "/gen3_gripper_controller/gripper_cmd");
    carton_sub_ = create_subscription<Stamped>("/perception/carton_pose_stable", 1,
        [this](Stamped::ConstSharedPtr p) {std::lock_guard lock(mutex_); carton_ = p;});
    joint_sub_ = create_subscription<Joints>("/joint_states", rclcpp::SensorDataQoS().keep_last(1),
        [this](Joints::ConstSharedPtr p) {std::lock_guard lock(mutex_); joints_ = p;});
    odom_sub_ = create_subscription<Odom>("/odometry/filtered",
        rclcpp::SensorDataQoS().keep_last(1),
        [this](Odom::ConstSharedPtr p) {
          std::lock_guard lock(mutex_);
          const auto & v = p->twist.twist;
          const double t = seconds(p->header);
          if (!(std::hypot(v.linear.x, v.linear.y) <= 0.01 && std::abs(v.angular.z) <= 0.02)) {
            still_ = 0;
          } else if (!still_ || t < odom_stamp_ || t - odom_stamp_ > 0.25) {
            still_ = t;
          }
          odom_stamp_ = t;
          odom_ = p;
      });
    server_ = rclcpp_action::create_server<Pick>(this, "/robot/manipulation/pick",
        [this](const auto &, const auto & goal) {
          if (busy_ || goal->object_id.empty() || robot_interfaces::pick_slot(goal->object_id).object != goal->object_id) {
            return rclcpp_action::GoalResponse::REJECT;
          }
          busy_ = true;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
        [](const auto &) {return rclcpp_action::CancelResponse::ACCEPT;},
        [this](const std::shared_ptr<Handle> & h) {
          active_ = h;
          work_ = std::async(std::launch::async, [this]() -> std::string {
            try {run(); return "";} catch (const std::exception & e) {return e.what();}
        });
      });
    timer_ = create_wall_timer(50ms, [this]() {
          if (!work_.valid() || work_.wait_for(0s) != std::future_status::ready) {return;}
          auto result = std::make_shared<Pick::Result>();
          result->detail = work_.get();
          result->step = step_;
          if (active_->is_canceling()) {
            result->detail = "PICK_CANCELED";
            active_->canceled(result);
          } else if (!result->detail.empty()) {
            active_->abort(result);
          } else {
            result->detail = "VISION_PICK_GRIP_CONFIRMED";
            active_->succeed(result);
          }
          RCLCPP_INFO(get_logger(), "Pick result: %s", result->detail.c_str());
          active_.reset();
          busy_ = false;
    });
  }

  void join() {if (work_.valid()) {work_.wait();}}

private:
  double value(const char * key) {return get_parameter(key).as_double();}
  static double seconds(const std_msgs::msg::Header & h) {return rclcpp::Time(h.stamp).seconds();}
  bool fresh(double t)
  {
    const auto age = now().seconds() - t;
    return t > 0 && age >= -0.02 && age <= 0.5;
  }
  void check_cancel()
  {
    if (!rclcpp::ok() || active_->is_canceling()) {throw std::runtime_error("PICK_CANCELED");}
  }
  Joints::ConstSharedPtr check()
  {
    check_cancel();
    std::lock_guard lock(mutex_);
    if (!still_ || still_ > settled_ || !fresh(odom_stamp_)) {
      throw std::runtime_error("BASE_MOVED_OR_STALE");
    }
    const auto & pose = odom_->pose.pose;
    if (!(std::hypot(pose.position.x - anchor_.position.x,
        pose.position.y - anchor_.position.y) < 0.005 &&
      std::abs(std::remainder(tf2::getYaw(pose.orientation) - tf2::getYaw(anchor_.orientation),
        2 * M_PI)) < 0.02))
    {
      throw std::runtime_error("BASE_DRIFT");
    }
    if (!joints_ || !fresh(seconds(joints_->header))) {throw std::runtime_error("STALE_JOINTS");}
    if (holding_ && std::abs(position(*joints_, finger) - held_) > 0.045) {
      throw std::runtime_error("GRIP_LOST_UNVERIFIED");
    }
    return joints_;
  }

  template<class Action>
  typename rclcpp_action::ClientGoalHandle<Action>::WrappedResult send(
    const std::shared_ptr<rclcpp_action::Client<Action>> & client,
    const typename Action::Goal & goal, double timeout)
  {
    if (!client->wait_for_action_server(3s)) {throw std::runtime_error("CONTROLLER_UNAVAILABLE");}
    check();
    auto abandoned = std::make_shared<std::atomic_bool>(false);
    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback = [client, abandoned](auto handle) {
        if (handle && *abandoned) {client->async_cancel_goal(handle);}
      };
    auto acceptance = client->async_send_goal(goal, options);
    if (acceptance.wait_for(5s) != std::future_status::ready) {
      *abandoned = true;
      if (acceptance.wait_for(0s) == std::future_status::ready && acceptance.get()) {
        client->async_cancel_goal(acceptance.get());
      }
      throw std::runtime_error("GOAL_ACCEPT_TIMEOUT");
    }
    auto handle = acceptance.get();
    if (!handle) {throw std::runtime_error("CONTROLLER_REJECTED");}
    auto result = client->async_get_result(handle);
    auto deadline = Clock::now() + std::chrono::duration<double>(timeout);
    try {
      while (result.wait_for(40ms) != std::future_status::ready) {
        check();
        if (Clock::now() > deadline) {throw std::runtime_error("CONTROLLER_TIMEOUT");}
      }
    } catch (...) {
      client->async_cancel_goal(handle);
      result.wait_for(2s);
      throw;
    }
    check();
    return result.get();
  }

  void move(const ArmPath & path, const char * step)
  {
    const auto & t = path.joint_trajectory;
    if (t.points.size() < 2 || t.joint_names.size() != 7) {
      throw std::runtime_error("INVALID_ARM_PATH");
    }
    auto j = check();
    for (size_t i = 0; i < t.joint_names.size(); ++i) {
      const double error = position(*j, t.joint_names[i]) - t.points.front().positions.at(i);
      if (!(std::abs(std::remainder(error, 2 * M_PI)) < 0.01)) {
        throw std::runtime_error("START_STATE_MISMATCH " + t.joint_names[i]);
      }
    }
    double last = -1;
    for (const auto & point : t.points) {
      const double time = rclcpp::Duration(point.time_from_start).seconds();
      if (time < 0 || time <= last) {throw std::runtime_error("INVALID_TIMING");}
      last = time;
    }
    RCLCPP_INFO(get_logger(), "Executing %s %.2f s", step, last);
    Arm::Goal goal;
    goal.trajectory = path;
    goal.controller_names = {"gen3_arm_controller"};
    auto result = send(arm_, goal, 10 + last * 4);
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result ||
      result.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
      throw std::runtime_error(std::string(step) + "_EXECUTION_FAILED");
    }
    const auto measured = check();
    for (size_t i = 0; i < t.joint_names.size(); ++i) {
      const double error = position(*measured, t.joint_names[i]) - t.points.back().positions.at(i);
      if (!(std::abs(std::remainder(error, 2 * M_PI)) < 0.01)) {
        throw std::runtime_error(std::string(step) + "_END_STATE_MISMATCH " + t.joint_names[i]);
      }
    }
  }

  double command(double target, bool close = false)
  {
    Hand::Goal goal;
    goal.command.position = target;
    auto result = send(hand_, goal, 12);
    if (!result.result || result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      throw std::runtime_error("GRIPPER_ACTION_FAILED");
    }
    const auto before = check();
    std::this_thread::sleep_for(200ms);
    const auto after = check();
    const double actual = position(*after, finger);
    RCLCPP_INFO(get_logger(), "Gripper %.4f stalled=%d reached=%d", actual,
      result.result->stalled, result.result->reached_goal);
    if (seconds(after->header) <= seconds(before->header) ||
      std::abs(actual - position(*before, finger)) > 0.015)
    {
      throw std::runtime_error("GRIPPER_UNSTABLE");
    }
    if (!close && (!result.result->reached_goal || std::abs(actual - target) > 0.025)) {
      throw std::runtime_error("GRIPPER_POSITION_FAILED");
    }
    if (close && (!result.result->stalled || std::abs(actual - grip_) > 0.045)) {
      throw std::runtime_error("GRASP_UNVERIFIED");
    }
    return actual;
  }

  void progress(const char * step)
  {
    step_ = step;
    auto feedback = std::make_shared<Pick::Feedback>();
    feedback->step = step_;
    feedback->ready_to_pick = step_ != "DETECT_OBJECT";
    active_->publish_feedback(feedback);
  }

  void run()
  {
    progress("DETECT_OBJECT");
    if (holding_) {throw std::runtime_error("GRIPPER_ALREADY_HOLDING");}
    const auto slot = robot_interfaces::pick_slot(active_->get_goal()->object_id);
    auto localizer = std::make_shared<rclcpp::AsyncParametersClient>(shared_from_this(), "/carton_localizer");
    if (!localizer->wait_for_service(3s)) {throw std::runtime_error("LOCALIZER_UNAVAILABLE");}
    auto selection = localizer->set_parameters({rclcpp::Parameter("target_level", slot.level)});
    if (selection.wait_for(3s) != std::future_status::ready || !selection.get().at(0).successful) {
      throw std::runtime_error("LEVEL_SELECTION_FAILED");
    }
    const double start = now().seconds();
    const auto deadline = Clock::now() + 12s;
    settled_ = 0;
    while (!settled_) {
      check_cancel();
      if (Clock::now() > deadline) {throw std::runtime_error("BASE_NOT_SETTLED");}
      std::this_thread::sleep_for(40ms);
      std::lock_guard lock(mutex_);
      if (still_ && fresh(odom_stamp_) && odom_stamp_ - std::max(still_, start) >= 0.5) {
        settled_ = odom_stamp_;
        anchor_ = odom_->pose.pose;
      }
    }
    auto rows = rows_;
    for (size_t i = 1; i < rows.size(); i += 6) {rows[i] += slot.column_offset;}
    // Reserve the other eight bays using nominal rack dimensions, never simulator poses.
    for (int column = -1; column <= 1; ++column) {
      for (int level = 1; level <= 3; ++level) {
        if (level == slot.level && column * 0.8 == slot.column_offset) {continue;}
        rows.insert(rows.end(), {level == 1 ? 0.089 : 0.069,
          0.1 + slot.column_offset - 0.8 * column, 0.665 + 0.2 * (level - 1),
          dims_[0], dims_[1], dims_[2]});
      }
    }
    auto rack_sub = create_subscription<Stamped>(
      "/rack_tags/tag_" + std::to_string(slot.tag) + "/reference_pose", 1,
      [this](Stamped::ConstSharedPtr p) {std::lock_guard lock(mutex_); rack_ = p;});
    Box carton;
    std::vector<Box> rack;
    const auto until = Clock::now() + 5s;
    while (rack.empty()) {
      check();
      if (Clock::now() > until) {throw std::runtime_error("VISION_TIMEOUT");}
      std::this_thread::sleep_for(30ms);
      std::lock_guard lock(mutex_);
      if (!carton_ || !rack_) {continue;}
      const double a = seconds(carton_->header), b = seconds(rack_->header);
      if (a <= settled_ || b <= settled_ || !fresh(a) || !fresh(b) || std::abs(a - b) > 0.25 ||
        carton_->header.frame_id != "base_footprint" || rack_->header.frame_id != "base_footprint")
      {
        continue;
      }
      carton = {carton_->pose, dims_};
      tf2::Transform ref, target;
      tf2::fromMsg(rack_->pose, ref);
      tf2::fromMsg(carton.pose, target);
      const auto p = (ref.inverse() * target).getOrigin();
      if (!(std::abs(p.x() - 0.089) < 0.065 && std::abs(p.y() - 0.1) < 0.075 &&
        std::abs(p.z() - slot.center_height()) < 0.018)) {continue;}
      rack = rack_boxes(rack_->pose, rows);
      // The planner only permits initial carton contact with rack_1.
      if (rack.size() <= static_cast<size_t>(slot.level)) {throw std::runtime_error("INVALID_RACK");}
      std::swap(rack[1], rack[slot.level]);
    }
    const auto goals = generate_grasp(carton.pose, config_);
    progress("PLAN_GRASP");
    RCLCPP_INFO(get_logger(), "Vision target %.4f %.4f %.4f",
      carton.pose.position.x, carton.pose.position.y, carton.pose.position.z);
    const GraspExecution execution{
      [&](const ArmPath & pre, const ArmPath & approach) {
        progress("OPEN_GRIPPER");
        command(0.0);
        progress("PRE_GRASP");
        move(pre, "PREGRASP");
        progress("APPROACH");
        move(approach, "APPROACH");
        progress("GRASP");
        command(grip_ - 0.05);
        held_ = command(grip_ + 0.05, true);
        holding_ = true;
        return held_;
      },
      [&](const ArmPath & lift, const ArmPath & retreat) {
        progress("LIFT");
        move(lift, "LIFT");
        progress("RETREAT");
        move(retreat, "RETREAT");
        progress("VERIFY_GRASP");
        check();
      }};
    plan_grasp(shared_from_this(), *check(), goals, rack, carton, grip_, &execution);
  }

  std::string step_;
  GraspConfig config_;
  std::array<double, 3> dims_;
  double grip_, settled_ = 0, held_ = 0, still_ = 0, odom_stamp_ = 0;
  bool busy_ = false, holding_ = false;
  Pose anchor_;
  std::vector<double> rows_;
  std::mutex mutex_;
  Stamped::ConstSharedPtr rack_, carton_;
  Joints::ConstSharedPtr joints_;
  Odom::ConstSharedPtr odom_;
  rclcpp::Subscription<Stamped>::SharedPtr carton_sub_;
  rclcpp::Subscription<Joints>::SharedPtr joint_sub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp_action::Client<Arm>::SharedPtr arm_;
  rclcpp_action::Client<Hand>::SharedPtr hand_;
  rclcpp_action::Server<Pick>::SharedPtr server_;
  std::shared_ptr<Handle> active_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::future<std::string> work_;
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_manipulation::VisionPickServer>();
  rclcpp::spin(node);
  node->join();
  rclcpp::shutdown();
}
