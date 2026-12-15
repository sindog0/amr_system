#include <chrono>
#include <cmath>
#include <memory>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"


using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("nav_goal_client");

  const double x = node->declare_parameter("goal_X", 0.0);
  const double y = node->declare_parameter("goal_y", 0.0);
  const double yaw = node->declare_parameter("goal_yaw", 0.0);

  auto client = rclcpp_action::create_client<NavigateToPose>(
    node, "/navigate_to_pose");

  if (!client->wait_for_action_server(std::chrono::seconds(5))) {
    RCLCPP_ERROR(node->get_logger(), "找不到 /navigate_to_pose action server");
    rclcpp::shutdown();
    return 1;
  }

  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = node->now();
  goal.pose.pose.position.x = x;
  goal.pose.pose.position.y = y;
  goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
  goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.feedback_callback = [node](
    GoalHandle::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
    {
      RCLCPP_INFO_THROTTLE(
        node->get_logger(), *node->get_clock(), 1000,
        "剩余距离 %.2f m", feedback->distance_remaining
      );
    };

  auto goal_future = client->async_send_goal(goal, options);
  if (rclcpp::spin_until_future_complete(node, goal_future) != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "等待 Nav2 接单时被中断");
    rclcpp::shutdown();
    return 1;
  }

  auto goal_handle = goal_future.get();
  if (!goal_handle) {
    RCLCPP_ERROR(node->get_logger(), "Nav2 拒绝了目标");
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "Nav2 已接单，等待执行结果");
  auto result_future = client->async_get_result(goal_handle);
  if (rclcpp::spin_until_future_complete(node, result_future) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(node->get_logger(), "等待导航结果时被中断");
    rclcpp::shutdown();
    return 1;
  }

  const auto result = result_future.get();
  int exit_code = 1;
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(node->get_logger(), "导航成功，已到达目标");
      exit_code = 0;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      if (result.result) {
        RCLCPP_ERROR(
          node->get_logger(), "导航失败，错误码 %u，详情 %s",
          static_cast<unsigned>(result.result->error_code),
          result.result->error_msg.c_str());
      } else {
        RCLCPP_ERROR(node->get_logger(), "导航失败");
      }
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_WARN(node->get_logger(), "导航已取消");
      break;
    default:
      RCLCPP_ERROR(node->get_logger(), "收到未知导航结果");
      break;
  }

  rclcpp::shutdown();
  return exit_code;
}
