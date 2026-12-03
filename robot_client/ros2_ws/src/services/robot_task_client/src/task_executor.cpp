#include <cmath>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_task_client/msg/task_status.hpp"
#include "robot_task_client/srv/cancel_task.hpp"
#include "robot_task_client/srv/submit_task.hpp"

class TaskExecutor : public rclcpp::Node
{
  using Navigate = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
  using CancelResponse = rclcpp_action::Client<Navigate>::CancelResponse;
  using Status = robot_task_client::msg::TaskStatus;
  using Submit = robot_task_client::srv::SubmitTask;
  using Cancel = robot_task_client::srv::CancelTask;

  struct ActiveTask
  {
    Status status;
    GoalHandle::SharedPtr goal;
    bool cancel_requested = false;
  };

public:
  TaskExecutor()
  : Node("task_executor")
  {
    nav_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose");
    status_pub_ = create_publisher<Status>(
      "robot/tasks/status", rclcpp::QoS(10).transient_local());
    submit_srv_ = create_service<Submit>(
      "robot/tasks/submit",
      [this](Submit::Request::SharedPtr request, Submit::Response::SharedPtr response) {
        submit(*request, *response);
      });
    cancel_srv_ = create_service<Cancel>(
      "robot/tasks/cancel",
      [this](Cancel::Request::SharedPtr request, Cancel::Response::SharedPtr response) {
        cancel(*request, *response);
      });
  }

private:
  bool is_active(const std::string & id) const
  {
    return active_ && active_->status.task_id == id;
  }

  void transition(const char * state, const std::string & detail = "")
  {
    active_->status.state = state;
    active_->status.detail = detail;
    status_pub_->publish(active_->status);
    RCLCPP_INFO(
      get_logger(), "Task %s: %s %s", active_->status.task_id.c_str(), state, detail.c_str());
  }

  void finish(const char * state, const std::string & detail = "", uint16_t error = 0)
  {
    active_->status.nav_error_code = error;
    transition(state, detail);
    finished_.emplace(active_->status.task_id, active_->status);
    active_.reset();
  }

  void submit(const Submit::Request & request, Submit::Response & response)
  {
    if (request.task_id.empty()) {
      response.reason = "INVALID_TASK_ID";
      return;
    }
    if (is_active(request.task_id)) {
      response.accepted = true;
      response.reason = "ALREADY_SUBMITTED";
      response.status = active_->status;
      return;
    }
    const auto previous = finished_.find(request.task_id);
    if (previous != finished_.end()) {
      response.accepted = true;
      response.reason = "ALREADY_SUBMITTED";
      response.status = previous->second;
      return;
    }
    if (active_) {
      response.reason = "BUSY";
      return;
    }
    if (!std::isfinite(request.x) || !std::isfinite(request.y) || !std::isfinite(request.yaw)) {
      response.reason = "INVALID_POSE";
      return;
    }
    if (!nav_->action_server_is_ready()) {
      response.reason = "NAV2_UNAVAILABLE";
      return;
    }

    active_.emplace();
    active_->status.task_id = request.task_id;
    active_->status.distance_remaining = -1.0F;
    transition("WAITING_NAV_ACCEPT");

    Navigate::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = request.x;
    goal.pose.pose.position.y = request.y;
    goal.pose.pose.orientation.z = std::sin(request.yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(request.yaw / 2.0);

    try {
      send_goal(goal, request.task_id);
      response.accepted = true;
      response.status = active_->status;
    } catch (const std::exception & error) {
      response.reason = "SEND_FAILED";
      finish("FAILED", error.what());
      response.status = finished_.at(request.task_id);
    }
  }

  void send_goal(const Navigate::Goal & goal, const std::string & id)
  {
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [this, id](GoalHandle::SharedPtr handle) {
      if (!is_active(id)) {
        return;
      }
      if (!handle) {
        finish("FAILED", "NAV2_REJECTED");
        return;
      }
      active_->goal = handle;
      if (active_->cancel_requested) {
        forward_cancel(id);
      } else {
        transition("NAVIGATING");
      }
    };
    options.feedback_callback = [this, id](
      GoalHandle::SharedPtr, std::shared_ptr<const Navigate::Feedback> feedback)
      {
        if (is_active(id)) {
          active_->status.distance_remaining = feedback->distance_remaining;
          status_pub_->publish(active_->status);
        }
      };
    options.result_callback = [this, id](const GoalHandle::WrappedResult & result) {
      if (!is_active(id)) {
        return;
      }
      switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          finish("SUCCEEDED");
          break;
        case rclcpp_action::ResultCode::CANCELED:
          finish("CANCELED");
          break;
        default:
          finish(
            "FAILED",
            result.result && !result.result->error_msg.empty() ?
            result.result->error_msg : "NAV2_EXECUTION_FAILED",
            result.result ? result.result->error_code : 0);
          break;
      }
    };
    nav_->async_send_goal(goal, options);
  }

  void cancel(const Cancel::Request & request, Cancel::Response & response)
  {
    if (!is_active(request.task_id)) {
      const auto previous = finished_.find(request.task_id);
      response.reason = previous == finished_.end() ? "TASK_NOT_FOUND" : "TASK_FINISHED";
      if (previous != finished_.end()) {
        response.status = previous->second;
      }
      return;
    }

    if (!active_->cancel_requested) {
      active_->cancel_requested = true;
      transition("CANCELING");
      if (active_->goal) {
        forward_cancel(request.task_id);
      }
    }
    response.accepted = active_->cancel_requested;
    if (!response.accepted) {
      response.reason = active_->status.detail;
    }
    response.status = active_->status;
  }

  void forward_cancel(const std::string & id)
  {
    try {
      nav_->async_cancel_goal(active_->goal, [this, id](CancelResponse::SharedPtr reply) {
        if (!is_active(id)) {
          return;
        }
        if (reply->return_code != CancelResponse::ERROR_NONE || reply->goals_canceling.empty()) {
          active_->cancel_requested = false;
          transition("NAVIGATING", "NAV2_CANCEL_REJECTED");
        }
      });
    } catch (const std::exception & error) {
      active_->cancel_requested = false;
      transition("NAVIGATING", error.what());
    }
  }

  std::optional<ActiveTask> active_;
  std::unordered_map<std::string, Status> finished_;
  rclcpp_action::Client<Navigate>::SharedPtr nav_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Service<Submit>::SharedPtr submit_srv_;
  rclcpp::Service<Cancel>::SharedPtr cancel_srv_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TaskExecutor>());
  rclcpp::shutdown();
  return 0;
}
