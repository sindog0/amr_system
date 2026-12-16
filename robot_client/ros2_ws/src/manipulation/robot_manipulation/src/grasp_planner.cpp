#include "robot_manipulation/grasp_planner.hpp"
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <geometric_shapes/shapes.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace robot_manipulation
{
namespace
{
using namespace moveit::core;
constexpr auto tool = "gen3_end_effector_link";
constexpr auto finger = "gen3_robotiq_85_left_knuckle_joint";
constexpr auto arm = "gen3_arm";
const std::set<std::string> pads = {
  "gen3_robotiq_85_left_finger_tip_link", "gen3_robotiq_85_right_finger_tip_link"};

Eigen::Isometry3d transform(const Pose & pose)
{
  Eigen::Isometry3d result;
  tf2::fromMsg(pose, result);
  return result;
}

shapes::ShapeConstPtr shape(const Box & b)
{
  return std::make_shared<shapes::Box>(b.size[0], b.size[1], b.size[2]);
}

void validate(planning_scene::PlanningScene & scene, RobotState & state, const std::string & step)
{
  state.update();
  collision_detection::CollisionRequest request;
  request.contacts = true;
  request.max_contacts = 20;
  collision_detection::CollisionResult result;
  scene.checkCollision(request, result, state);
  for (const auto & [pair, contacts] : result.contacts) {
    // Only the carton may rest on the supporting shelf at the start of lift.
    if ((pair.first == "carton" && pair.second == "rack_1") ||
      (pair.second == "carton" && pair.first == "rack_1"))
    {
      if (step == "lift" && std::all_of(contacts.begin(), contacts.end(),
        [](const auto & c) {return c.depth <= 0.002;})) {continue;}
    }
    throw std::runtime_error(step + " collision: " + pair.first + " / " + pair.second);
  }
  if (result.collision && result.contacts.empty()) {throw std::runtime_error(step + " collision");}
}

void set_finger(RobotState & state, double angle)
{
  state.setJointPositions(state.getRobotModel()->getJointModel(finger), &angle);
  state.update();
}
}

moveit_msgs::msg::DisplayTrajectory preview_plan(
  const rclcpp::Node::SharedPtr & node, const sensor_msgs::msg::JointState & joints,
  const Targets & goals, const std::vector<Box> & rack, const Box & carton, double grip)
{
  robot_model_loader::RobotModelLoader loader(node);
  const auto model = loader.getModel();
  if (!model || model->getModelFrame() != "base_footprint" || !model->hasJointModel(finger)) {
    throw std::runtime_error("Expected Gen3 model in base_footprint");
  }
  const auto group = model->getJointModelGroup(arm);
  if (!group || !group->getSolverInstance()) {throw std::runtime_error("Missing arm IK solver");}
  auto scene = std::make_shared<planning_scene::PlanningScene>(model);
  for (size_t i = 0; i < rack.size(); ++i) {
    scene->getWorldNonConst()->addToObject("rack_" + std::to_string(i),
      shape(rack[i]), transform(rack[i].pose));
  }
  scene->getWorldNonConst()->addToObject("carton", shape(carton), transform(carton.pose));
  auto & start = scene->getCurrentStateNonConst();
  for (const auto & name : group->getVariableNames()) {
    auto it = std::find(joints.name.begin(), joints.name.end(), name);
    if (it == joints.name.end()) {throw std::runtime_error("Missing " + name);}
    const double value = joints.position.at(it - joints.name.begin());
    if (!std::isfinite(value)) {throw std::runtime_error("Bad joint state");}
    start.setVariablePosition(name, value);
  }
  // Simulate an open hand. No controller or move_group execution client is created.
  set_finger(start, 0.0);
  validate(*scene, start, "start");
  planning_pipeline::PlanningPipeline pipeline(model, node, "ompl");
  planning_interface::MotionPlanRequest request;
  request.group_name = arm;
  request.workspace_parameters.header.frame_id = model->getModelFrame();
  auto & bounds = request.workspace_parameters;
  bounds.min_corner.x = bounds.min_corner.y = bounds.min_corner.z = -2.0;
  bounds.max_corner.x = bounds.max_corner.y = bounds.max_corner.z = 2.0;
  request.allowed_planning_time = 3.0;
  request.num_planning_attempts = 2;
  request.max_velocity_scaling_factor = 0.1;
  request.max_acceleration_scaling_factor = 0.1;
  robotStateToRobotStateMsg(start, request.start_state);
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "base_footprint";
  goal.pose = goals[0];
  request.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(
    tool, goal, 0.0005, 0.003));
  moveit_msgs::msg::DisplayTrajectory display;
  display.model_id = model->getName();
  display.trajectory_start = request.start_state;
  planning_interface::MotionPlanResponse response;
  if (!pipeline.generatePlan(scene, request, response) || !response.trajectory ||
    response.trajectory->empty()) {throw std::runtime_error("Pregrasp planning failed");}
  for (size_t i = 0; i < response.trajectory->getWayPointCount(); ++i) {
    auto state = response.trajectory->getWayPoint(i);
    validate(*scene, state, "pregrasp");
  }
  response.trajectory->getRobotTrajectoryMsg(display.trajectory.emplace_back());
  RobotState current(response.trajectory->getLastWayPoint());
  auto linear = [&](size_t index, const std::string & step) {
      std::vector<RobotStatePtr> path;
      std::string collision;
      auto valid = [&](RobotState * state, const JointModelGroup * jmg, const double * values) {
          state->setJointGroupPositions(jmg, values);
          state->update();
          try {
            validate(*scene, *state, step);
            return true;
          } catch (const std::runtime_error & e) {
            collision = e.what();
            return false;
          }
        };
      double fraction = CartesianInterpolator::computeCartesianPath(
        &current, group, path, model->getLinkModel(tool), transform(goals[index]), true,
        MaxEEFStep(0.005), CartesianPrecision{}, valid, kinematics::KinematicsQueryOptions{});
      RCLCPP_INFO(node->get_logger(), "%s %.2f%%", step.c_str(), fraction * 100);
      if (fraction < 1.0 || path.size() < 2) {
        throw std::runtime_error(collision.empty() ? step + " incomplete" : collision);
      }
      robot_trajectory::RobotTrajectory segment(model, group);
      for (auto & waypoint : path) {
        validate(*scene, *waypoint, step);
        segment.addSuffixWayPoint(*waypoint, 0.1);
      }
      segment.getRobotTrajectoryMsg(display.trajectory.emplace_back());
      current = *path.back();
    };
  linear(1, "approach");
  for (const auto & pad : pads) {
    scene->getAllowedCollisionMatrixNonConst().setEntry("carton", pad, true);
  }
  // Include finger motion in the visualization at the end of the approach.
  auto & closing = display.trajectory.back().joint_trajectory;
  closing.joint_names.push_back(finger);
  for (auto & point : closing.points) {
    point.positions.push_back(0.0);
    if (!point.velocities.empty()) {point.velocities.push_back(0.0);}
    if (!point.accelerations.empty()) {point.accelerations.push_back(0.0);}
  }
  for (int i = 1; i <= 20; ++i) {
    set_finger(current, grip * i / 20);
    validate(*scene, current, "closure");
    auto point = closing.points.back();
    point.positions.back() = grip * i / 20;
    point.time_from_start = rclcpp::Duration(point.time_from_start) +
      rclcpp::Duration::from_seconds(0.05);
    closing.points.push_back(point);
  }
  // Verify both calibrated 2F-85 pad centers lie on opposite carton side faces.
  const Eigen::Isometry3d from_base = transform(carton.pose).inverse();
  for (const auto & pad : pads) {
    const double sign = pad.find("left") != std::string::npos ? 1 : -1;
    const Eigen::Vector3d contact = from_base * current.getGlobalLinkTransform(pad) *
      Eigen::Vector3d(-sign * 0.02526, 0, 0.031);
    if (std::abs(contact.y() - sign * carton.size[1] / 2) > 0.002 ||
      std::abs(contact.x()) >= carton.size[0] / 2 || std::abs(contact.z()) >= carton.size[2] / 2)
    {
      throw std::runtime_error("Pad misses carton side: " + pad);
    }
  }
  scene->getWorldNonConst()->removeObject("carton");
  current.attachBody("carton",
      current.getGlobalLinkTransform(tool).inverse() * transform(carton.pose),
    {shape(carton)}, {Eigen::Isometry3d::Identity()}, pads, tool);
  validate(*scene, current, "lift");
  linear(2, "lift");
  linear(3, "retreat");
  return display;
}
}
