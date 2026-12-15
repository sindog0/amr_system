#include "robot_manipulation/pick_executor.hpp"
#include "robot_sim_evaluation/factory_rack_scene.hpp"

#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/wait_for_message.hpp>
#include <std_msgs/msg/string.hpp>

namespace
{

void load_description(
  const rclcpp::Node::SharedPtr & node, const std::string & name,
  const char * hint)
{
  using namespace std::chrono_literals;
  std_msgs::msg::String message;
  if (!rclcpp::wait_for_message(
      message, node, "/" + name, 3s, rclcpp::QoS(1).transient_local()) ||
    message.data.empty())
  {
    throw std::runtime_error("No model received on /" + name + ". " + hint);
  }
  node->declare_parameter(name, message.data);
}

geometry_msgs::msg::PoseStamped read_pose(rclcpp::Node & node, const std::string & name)
{
  const auto values = node.declare_parameter(name, std::vector<double>{});
  if (values.size() != 7) {
    throw std::invalid_argument(name + " must be [x, y, z, qx, qy, qz, qw]");
  }
  for (double value : values) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument(name + " contains a non-finite value");
    }
  }

  const double norm = std::hypot(
    std::hypot(values[3], values[4]), std::hypot(values[5], values[6]));
  if (!std::isfinite(norm) || norm < 1e-6) {
    throw std::invalid_argument(name + " has an invalid quaternion");
  }

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "base_footprint";
  pose.pose.position.x = values[0];
  pose.pose.position.y = values[1];
  pose.pose.position.z = values[2];
  pose.pose.orientation.x = values[3] / norm;
  pose.pose.orientation.y = values[4] / norm;
  pose.pose.orientation.z = values[5] / norm;
  pose.pose.orientation.w = values[6] / norm;
  return pose;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread ros_thread;
  int exit_code = 1;

  try {
    const auto node = std::make_shared<rclcpp::Node>("pick_demo");
    const robot_manipulation::PickTarget target{
      node->declare_parameter<std::string>("object_id", "rack_b_l01_c02"),
      read_pose(*node, "pregrasp"),
      read_pose(*node, "grasp"),
      read_pose(*node, "retreat"),
      node->declare_parameter<double>("lift_m", 0.03)
    };

    load_description(node, "robot_description", "Start the Gen3 Gazebo simulation first.");
    load_description(node, "robot_description_semantic", "Start the Gen3 MoveIt demo launch.");

    executor.add_node(node);
    ros_thread = std::thread([&executor]() {executor.spin();});

    robot_sim_evaluation::FactoryRackScene scene(node);
    scene.load();
    robot_manipulation::PickExecutor picker(node);
    const auto result = picker.run(target);

    using robot_manipulation::PickOutcome;
    switch (result.outcome) {
      case PickOutcome::Canceled:
      case PickOutcome::Failed:
        RCLCPP_ERROR(node->get_logger(), "Pick failed: %s", result.detail.c_str());
        break;
      case PickOutcome::Unverified:
        RCLCPP_WARN(node->get_logger(), "%s", result.detail.c_str());
        exit_code = 2;
        break;
      case PickOutcome::Succeeded:
        RCLCPP_INFO(node->get_logger(), "Pick verified");
        exit_code = 0;
        break;
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("pick_demo"), "%s", error.what());
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  if (ros_thread.joinable()) {
    ros_thread.join();
  }
  return exit_code;
}
