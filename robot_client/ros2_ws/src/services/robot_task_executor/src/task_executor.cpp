#include <robot_interfaces/pick_slot.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_interfaces/action/pick_at_dock.hpp"
#include "robot_interfaces/msg/task_status.hpp"
#include "robot_interfaces/srv/cancel_task.hpp"
#include "robot_interfaces/srv/submit_task.hpp"
#include "robot_task_executor/task.hpp"
#include "robot_task_executor/dock_and_pick.hpp"

class TaskExecutor : public rclcpp::Node
{
  using Pick = robot_interfaces::action::PickAtDock;
  using Navigate = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
  using CancelResponse = rclcpp_action::Client<Navigate>::CancelResponse;
  using Status = robot_interfaces::msg::TaskStatus;
  using Submit = robot_interfaces::srv::SubmitTask;
  using Cancel = robot_interfaces::srv::CancelTask;

  using Task = robot_task_executor::Task;
  using TaskPhase = robot_task_executor::TaskPhase;
  using TaskStep = robot_task_executor::TaskStep;
  using TaskType = robot_task_executor::TaskType;
  using PickResult = robot_task_executor::PickResult;
  using PickOutcome = robot_task_executor::PickOutcome;

  struct ActiveTask
  {
    Task task;
    GoalHandle::SharedPtr goal;
    bool cancel_requested = false;
  };

public:
  TaskExecutor()
  : Node("task_executor")
  {
    pick_node_ = std::make_shared<rclcpp::Node>(
      "task_pick_worker", rclcpp::NodeOptions().use_global_arguments(false).parameter_overrides(
        {get_parameter("use_sim_time")}));
    pick_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {poll_pick();});
    pick_server_ = rclcpp_action::create_client<Pick>(this, "/robot/manipulation/pick");
    nav_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose");
    status_pub_ = create_publisher<Status>(
      "robot/tasks/status", rclcpp::QoS(10).transient_local());
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
          if (active_) {
            status_pub_->publish(to_status(active_->task));
          } else {
            status_pub_->publish(last_finished_ ? to_status(*last_finished_) : Status{});
          }
    });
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

  rclcpp::Node::SharedPtr pick_node() const
  {
    return pick_node_;
  }

private:
  static Status to_status(const Task & task)
  {
    // Keep the existing ROS status strings at the message boundary.
    Status status;
    status.task_id = task.id;
    status.distance_remaining = task.distance_remaining;
    status.nav_error_code = task.nav_error_code;
    status.detail = task.detail;

    switch (task.phase) {
      case TaskPhase::WaitingForStepAcceptance:
        if (task.step == TaskStep::Navigate) {
          status.state = "WAITING_NAV_ACCEPT";
        }
        break;
      case TaskPhase::Running:
        if (task.step == TaskStep::Navigate) {
          status.state = "NAVIGATING";
        } else if (task.step == TaskStep::Dock) {
          status.state = "DOCKING";
        } else {
          status.state = "PICKING";
        }
        break;
      case TaskPhase::Canceling: status.state = "CANCELING"; break;
      case TaskPhase::Succeeded: status.state = "SUCCEEDED"; break;
      case TaskPhase::Failed: status.state = "FAILED"; break;
      case TaskPhase::Canceled: status.state = "CANCELED"; break;
    }
    return status;
  }

  bool is_active(const std::string & id) const
  {
    return active_ && active_->task.id == id;
  }

  void transition(TaskPhase phase, const std::string & detail = "")
  {
    auto & task = active_->task;
    task.phase = phase;
    task.detail = detail;
    const auto status = to_status(task);
    status_pub_->publish(status);
    RCLCPP_INFO(
      get_logger(), "Task %s: %s %s", task.id.c_str(), status.state.c_str(), detail.c_str());
  }

  void finish(TaskPhase phase, const std::string & detail = "", std::uint16_t error = 0)
  {
    active_->task.nav_error_code = error;
    transition(phase, detail);
    last_finished_ = active_->task;
    finished_.emplace(last_finished_->id, *last_finished_);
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
      response.status = to_status(active_->task);
      return;
    }
    const auto previous = finished_.find(request.task_id);
    if (previous != finished_.end()) {
      response.accepted = true;
      response.reason = "ALREADY_SUBMITTED";
      response.status = to_status(previous->second);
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
    const bool pick = request.task_type == "navigate_and_pick";
    if (!pick && !request.task_type.empty() && request.task_type != "navigate") {
      response.reason = "UNSUPPORTED_TASK_TYPE";
      return;
    }
    if (pick && !robot_interfaces::pick_slot(request.pick_target_id)) {
      response.reason = "UNSUPPORTED_PICK_TARGET";
      return;
    }
    if (pick && !pick_server_->action_server_is_ready()) {
      response.reason = "PICK_SERVER_UNAVAILABLE";
      return;
    }
    if (!nav_->action_server_is_ready()) {
      response.reason = "NAV2_UNAVAILABLE";
      return;
    }

    active_ = ActiveTask{
      Task{request.task_id, TaskStep::Navigate},
      nullptr};
    active_->task.type = pick ? TaskType::NavigateAndPick : TaskType::Navigate;
    active_->task.pick_target_id = robot_interfaces::pick_slot(request.pick_target_id).object;
    transition(TaskPhase::WaitingForStepAcceptance);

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
      response.status = to_status(active_->task);
    } catch (const std::exception & error) {
      response.reason = "SEND_FAILED";
      finish(TaskPhase::Failed, error.what());
      response.status = to_status(finished_.at(request.task_id));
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
          finish(TaskPhase::Failed, "NAV2_REJECTED");
          return;
        }
        active_->goal = handle;
        if (active_->cancel_requested) {
          forward_cancel(id);
        } else {
          transition(TaskPhase::Running);
        }
      };
    options.feedback_callback = [this, id](
      GoalHandle::SharedPtr, std::shared_ptr<const Navigate::Feedback> feedback)
      {
        if (is_active(id)) {
          active_->task.distance_remaining = feedback->distance_remaining;
          status_pub_->publish(to_status(active_->task));
        }
      };
    options.result_callback = [this, id](const GoalHandle::WrappedResult & result) {
        if (!is_active(id)) {
          return;
        }
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            if (active_->cancel_requested) {
              finish(TaskPhase::Canceled);
            } else if (active_->task.type == TaskType::NavigateAndPick) {
              start_pick();
            } else {
              finish(TaskPhase::Succeeded);
            }
            break;
          case rclcpp_action::ResultCode::CANCELED:
            finish(TaskPhase::Canceled);
            break;
          default:
            finish(
            TaskPhase::Failed,
            result.result && !result.result->error_msg.empty() ?
            result.result->error_msg : "NAV2_EXECUTION_FAILED",
            result.result ? result.result->error_code : 0);
            break;
        }
      };
    nav_->async_send_goal(goal, options);
  }

  void start_pick()
  {
    active_->goal.reset();
    active_->task.step = TaskStep::Dock;
    active_->task.distance_remaining = 0.0F;
    try {
      pick_cancel_ = std::make_shared<std::atomic_bool>(false);
      dock_complete_ = std::make_shared<std::atomic_bool>(false);
      pick_future_ = std::async(std::launch::async,
          [node = pick_node_, object_id = active_->task.pick_target_id,
          cancel = pick_cancel_, dock_complete = dock_complete_]() {
            return robot_task_executor::pick_at_dock(node, object_id, [cancel]() {
                     return cancel->load() || !rclcpp::ok();
          }, [dock_complete]() {dock_complete->store(true);});
        });
      transition(TaskPhase::Running, "NAVIGATION_SUCCEEDED_STARTING_APRILTAG_DOCKING");
    } catch (const std::exception & error) {
      finish(TaskPhase::Failed, error.what());
    }
  }

  void poll_pick()
  {
    if (!pick_future_.valid()) {
      return;
    }
    if (active_->task.step == TaskStep::Dock && dock_complete_->load()) {
      active_->task.step = TaskStep::Pick;
      if (!active_->cancel_requested) {
        transition(TaskPhase::Running, "APRILTAG_DOCK_SUCCEEDED_STARTING_PICK");
      }
    }
    if (pick_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return;
    }
    try {
      const auto result = pick_future_.get();
      if (result.outcome == PickOutcome::Succeeded) {
        finish(TaskPhase::Succeeded, result.detail);
      } else if (result.outcome == PickOutcome::Canceled || active_->cancel_requested) {
        finish(TaskPhase::Canceled, result.detail);
      } else {
        finish(TaskPhase::Failed, result.detail);
      }
    } catch (const std::exception & error) {
      finish(TaskPhase::Failed, error.what());
    }
  }

  void cancel(const Cancel::Request & request, Cancel::Response & response)
  {
    if (!is_active(request.task_id)) {
      const auto previous = finished_.find(request.task_id);
      response.reason = previous == finished_.end() ? "TASK_NOT_FOUND" : "TASK_FINISHED";
      if (previous != finished_.end()) {
        response.status = to_status(previous->second);
      }
      return;
    }

    if (!active_->cancel_requested) {
      active_->cancel_requested = true;
      transition(TaskPhase::Canceling);
      if (active_->task.step != TaskStep::Navigate) {
        pick_cancel_->store(true);
      } else if (active_->goal) {
        forward_cancel(request.task_id);
      }
    }
    response.accepted = active_->cancel_requested;
    if (!response.accepted) {
      response.reason = active_->task.detail;
    }
    response.status = to_status(active_->task);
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
            transition(TaskPhase::Running, "NAV2_CANCEL_REJECTED");
          }
      });
    } catch (const std::exception & error) {
      active_->cancel_requested = false;
      transition(TaskPhase::Running, error.what());
    }
  }

  std::optional<ActiveTask> active_;
  std::optional<Task> last_finished_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  std::unordered_map<std::string, Task> finished_;
  rclcpp_action::Client<Navigate>::SharedPtr nav_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Service<Submit>::SharedPtr submit_srv_;
  rclcpp::Service<Cancel>::SharedPtr cancel_srv_;
  rclcpp_action::Client<Pick>::SharedPtr pick_server_;
  rclcpp::Node::SharedPtr pick_node_;
  rclcpp::TimerBase::SharedPtr pick_timer_;
  std::shared_ptr<std::atomic_bool> pick_cancel_;
  std::shared_ptr<std::atomic_bool> dock_complete_;
  std::future<PickResult> pick_future_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<TaskExecutor>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(node->pick_node());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
