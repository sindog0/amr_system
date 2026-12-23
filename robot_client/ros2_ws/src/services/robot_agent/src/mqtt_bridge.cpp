#include <robot_interfaces/pick_slot.hpp>
#include <mosquitto.h>
#include <mqtt_protocol.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <ctime>
#include <deque>
#include <unordered_map>
#include <iomanip>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <tuple>

#include "action_msgs/msg/goal_status_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/task_status.hpp"
#include "robot_interfaces/srv/submit_task.hpp"
#include "robot_interfaces/srv/cancel_task.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
using Json = nlohmann::json;
using Battery = sensor_msgs::msg::BatteryState;
using CancelTask = robot_interfaces::srv::CancelTask;
using SubmitTask = robot_interfaces::srv::SubmitTask;
using TaskStatus = robot_interfaces::msg::TaskStatus;
using Goal = action_msgs::msg::GoalStatus;
using namespace std::chrono_literals;

void check(int result)
{
  if (result != MOSQ_ERR_SUCCESS) {
    throw std::runtime_error(mosquitto_strerror(result));
  }
}

Json finiteNumber(float value)
{
  return std::isfinite(value) ? Json(value) : Json(nullptr);
}

std::string timestamp()
{
  const auto now = std::chrono::system_clock::now();
  const auto seconds = std::chrono::floor<std::chrono::seconds>(now);
  const auto utc = std::chrono::system_clock::to_time_t(seconds);
  std::tm calendar{};
  gmtime_r(&utc, &calendar);
  std::ostringstream stream;
  stream << std::put_time(&calendar, "%FT%T") << '.' << std::setfill('0') << std::setw(3)
         << std::chrono::duration_cast<std::chrono::milliseconds>(now - seconds).count() << 'Z';
  return stream.str();
}

const char * batteryStatus(uint8_t status)
{
  switch (status) {
    case Battery::POWER_SUPPLY_STATUS_CHARGING: return "charging";
    case Battery::POWER_SUPPLY_STATUS_DISCHARGING: return "discharging";
    case Battery::POWER_SUPPLY_STATUS_NOT_CHARGING: return "not_charging";
    case Battery::POWER_SUPPLY_STATUS_FULL: return "full";
    default: return "unknown";
  }
}

const char * navigationStatus(uint8_t status)
{
  switch (status) {
    case Goal::STATUS_ACCEPTED: return "accepted";
    case Goal::STATUS_EXECUTING: return "executing";
    case Goal::STATUS_CANCELING: return "canceling";
    case Goal::STATUS_SUCCEEDED: return "succeeded";
    case Goal::STATUS_CANCELED: return "canceled";
    case Goal::STATUS_ABORTED: return "aborted";
    default: return "unknown";
  }
}

class MqttBridge final : public rclcpp::Node
{
public:
  MqttBridge()
  : Node("mqtt_bridge"), battery_stamp_(0, 0, get_clock()->get_clock_type()),
    tf_(get_clock()), listener_(tf_)
  {
    robot_id_ = declare_parameter<std::string>("robot_id", "factory-amr-01");
    host_ = declare_parameter<std::string>("broker_host", "127.0.0.1");
    port_ = declare_parameter<int>("broker_port", 1883);
    accept_orders_ = declare_parameter<bool>("accept_orders", true);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    if (!std::regex_match(robot_id_, std::regex("[A-Za-z0-9_-]+")) ||
        host_.empty() || port_ < 1 || port_ > 65535)
    {
      throw std::invalid_argument("Invalid robot_id or MQTT broker address");
    }

    const auto prefix = "rms/robot/" + robot_id_;
    state_topic_ = prefix + "/state";
    order_topic_ = prefix + "/order";
    ack_topic_ = order_topic_ + "/ack";
    connection_topic_ = prefix + "/connection";
    const auto id = "robot-agent-" + robot_id_;
    client_.reset(mosquitto_new(id.c_str(), true, this));
    if (!client_) {
      throw std::runtime_error("Cannot initialize MQTT client");
    }
    check(mosquitto_int_option(client_.get(), MOSQ_OPT_PROTOCOL_VERSION, MQTT_PROTOCOL_V5));
    const auto offline = connection(false);
    check(mosquitto_will_set(
      client_.get(), connection_topic_.c_str(), offline.size(), offline.data(), 1, true));
    check(mosquitto_reconnect_delay_set(client_.get(), 1, 15, true));
    mosquitto_connect_v5_callback_set(client_.get(), onConnect);
    mosquitto_disconnect_v5_callback_set(client_.get(), onDisconnect);
    mosquitto_publish_v5_callback_set(client_.get(), onPublish);
    mosquitto_message_v5_callback_set(client_.get(), onMessage);
    submit_task_ = create_client<SubmitTask>("robot/tasks/submit");
    cancel_task_ = create_client<CancelTask>("robot/tasks/cancel");
    task_status_sub_ = create_subscription<TaskStatus>(
      "robot/tasks/status", rclcpp::QoS(10),
      [this](TaskStatus::ConstSharedPtr status) { observeTask(status); });
    order_timer_ = create_wall_timer(100ms, [this]() { processOrders(); });

    using StatusArray = action_msgs::msg::GoalStatusArray;
    battery_sub_ = create_subscription<Battery>(
      "/battery_state", rclcpp::SensorDataQoS().keep_last(1),
      [this](Battery::ConstSharedPtr msg) {
        battery_stamp_ = now();
        battery_ = msg->present ? Json{
          {"percentage", msg->percentage >= 0.0 && msg->percentage <= 1.0 ?
            Json(msg->percentage) : Json(nullptr)},
          {"voltage_v", finiteNumber(msg->voltage)}, {"current_a", finiteNumber(msg->current)},
          {"status", batteryStatus(msg->power_supply_status)}} : Json(nullptr);
      });
    navigation_sub_ = create_subscription<StatusArray>(
      "/navigate_to_pose/_action/status", rclcpp::QoS(1).transient_local(),
      [this](StatusArray::ConstSharedPtr msg) {
        const auto latest = std::max_element(
          msg->status_list.begin(), msg->status_list.end(), [](const auto & a, const auto & b) {
            const auto & x = a.goal_info.stamp;
            const auto & y = b.goal_info.stamp;
            return std::tie(x.sec, x.nanosec) < std::tie(y.sec, y.nanosec);
          });
        navigation_ = latest == msg->status_list.end() ? "unknown" : navigationStatus(latest->status);
      });
    timer_ = create_wall_timer(1s, [this]() {
      if (!network_started_) {
        startNetwork();
      } else {
        publishState();
      }
    });
    RCLCPP_INFO(get_logger(), "MQTT broker %s:%d, state topic %s",
      host_.c_str(), port_, state_topic_.c_str());
  }

  ~MqttBridge() override
  {
    if (!network_started_) {
      return;
    }
    int reason = MQTT_RC_NORMAL_DISCONNECTION;
    {
      std::unique_lock lock(mqtt_mutex_);
      stopping_ = true;
      if (connected_) {
        const auto payload = connection(false);
        const auto result = publish(connection_topic_, payload, &offline_mid_);
        if (result != MOSQ_ERR_SUCCESS ||
            !mqtt_event_.wait_for(lock, 2s, [this]() { return offline_acked_ || !connected_; }))
        {
          reason = MQTT_RC_DISCONNECT_WITH_WILL_MSG;
        }
      }
    }
    mosquitto_disconnect_v5(client_.get(), reason, nullptr);
    mosquitto_loop_stop(client_.get(), true);
  }

private:
  void startNetwork()
  {
    auto result = mosquitto_connect_async(client_.get(), host_.c_str(), port_, 10);
    if (result == MOSQ_ERR_SUCCESS) {
      result = mosquitto_loop_start(client_.get());
    }
    network_started_ = result == MOSQ_ERR_SUCCESS;
    if (!network_started_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for MQTT broker: %s", mosquitto_strerror(result));
    }
  }

  std::string connection(bool online) const
  {
    return Json{{"robot_id", robot_id_}, {"online", online}}.dump();
  }

  int publish(
    const std::string & topic, const std::string & payload, int * mid = nullptr,
    const mosquitto_property * properties = nullptr)
  {
    return mosquitto_publish_v5(
      client_.get(), mid, topic.c_str(), payload.size(), payload.data(), 1, true, properties);
  }

  static void onConnect(mosquitto * client, void * userdata, int reason, int, const mosquitto_property *)
  {
    auto & node = *static_cast<MqttBridge *>(userdata);
    std::lock_guard lock(node.mqtt_mutex_);
    node.connected_ = reason == MQTT_RC_SUCCESS;
    if (node.connected_ && !node.stopping_) {
      const auto subscribed = mosquitto_subscribe_v5(
        client, nullptr, node.order_topic_.c_str(), 2,
        MQTT_SUB_OPT_SEND_RETAIN_NEVER | MQTT_SUB_OPT_RETAIN_AS_PUBLISHED, nullptr);
      if (subscribed != MOSQ_ERR_SUCCESS) {
        RCLCPP_WARN(node.get_logger(), "Unable to subscribe to orders: %s", mosquitto_strerror(subscribed));
      }
      node.publish(node.connection_topic_, node.connection(true));
      RCLCPP_INFO(node.get_logger(), "MQTT connected");
    } else if (!node.connected_) {
      RCLCPP_WARN(node.get_logger(), "MQTT connection rejected: %d", reason);
    }
  }

  static void onMessage(
    mosquitto *, void * userdata, const mosquitto_message * message, const mosquitto_property *)
  {
    auto & node = *static_cast<MqttBridge *>(userdata);
    if (message->retain || message->payloadlen <= 0 || message->payloadlen > 4096 ||
        node.order_topic_ != message->topic)
    {
      return;
    }
    std::lock_guard lock(node.mqtt_mutex_);
    if (node.incoming_.size() < 32) {
      node.incoming_.emplace_back(static_cast<const char *>(message->payload), message->payloadlen);
    }
  }

  static Json task_metadata(const TaskStatus & task)
  {
    return {{"lifecycle", task.lifecycle}, {"step", task.step}, {"error_code", task.error_code},
      {"severity", task.severity}, {"nav_error_code", task.nav_error_code}};
  }

  void feedback(const std::string & id, const char * status, const char * reason = "",
    const TaskStatus * task = nullptr)
  {
    Json event = {{"robot_id", robot_id_}, {"order_id", id}, {"status", status},
      {"reason", reason}, {"timestamp", timestamp()}};
    if (task) {event.update(task_metadata(*task));}
    if (seen_.find(id) == seen_.end()) {
      history_.push_back(id);
      if (history_.size() > 256) {
        seen_.erase(history_.front());
        history_.pop_front();
      }
    }
    seen_[id] = event;
    queueFeedback(event);
  }

  void queueFeedback(const Json & event)
  {
    pending_feedback_.push_back(event.dump());
    if (pending_feedback_.size() > 256) {
      pending_feedback_.pop_front();
    }
  }

  void processOrders()
  {
    if (!active_order_.empty() && std::chrono::steady_clock::now() - active_order_confirmed_ > 5s) {
      RCLCPP_WARN(get_logger(), "Lost task tracking for %s, releasing the local order slot",
        active_order_.c_str());
      active_order_.clear();
    }
    const auto request_cutoff = std::chrono::system_clock::now() - 5s;
    submit_task_->prune_requests_older_than(request_cutoff);
    cancel_task_->prune_requests_older_than(request_cutoff);
    std::deque<std::string> messages;
    {
      std::lock_guard lock(mqtt_mutex_);
      messages.swap(incoming_);
    }
    for (const auto & message : messages) {
      submitOrder(Json::parse(message, nullptr, false));
    }
    std::lock_guard lock(mqtt_mutex_);
    while (connected_ && !pending_feedback_.empty()) {
      const auto & payload = pending_feedback_.front();
      const auto result = mosquitto_publish_v5(
        client_.get(), nullptr, ack_topic_.c_str(), payload.size(), payload.data(), 1, false, nullptr);
      if (result != MOSQ_ERR_SUCCESS) break;
      pending_feedback_.pop_front();
    }
  }

  void submitOrder(const Json & order)
  {
    if (!order.is_object() || !order.contains("order_id") || !order["order_id"].is_string()) return;
    const auto id = order["order_id"].get<std::string>();
    static const std::regex valid_id("[A-Za-z0-9_-]{1,64}");
    if (!std::regex_match(id, valid_id)) return;
    try {
      if (order.at("robot_id").get<std::string>() != robot_id_) return;
      if (order.value("type", "") == "cancel") {
        cancelOrder(id, order);
        return;
      }
      if (const auto previous = seen_.find(id); previous != seen_.end()) {
        queueFeedback(previous->second);
        return;
      }
      if (active_order_ == id) return;
      const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      if (order.at("expires_at_ms").get<int64_t>() <= now_ms) {
        feedback(id, "rejected", "expired");
        return;
      }
      if (!accept_orders_ || !active_order_.empty() || !submit_task_->service_is_ready()) {
        feedback(id, "rejected", !accept_orders_ ? "orders_disabled" :
          !active_order_.empty() ? "busy" : "task_executor_unavailable");
        return;
      }
      const auto & target = order.at("target");
      const bool pick = order.at("type") == "navigate_and_pick";
      const auto slot = robot_interfaces::pick_slot(order.value("slot_id", ""));
      if ((!pick && order.at("type") != "navigate") || target.at("frame_id") != map_frame_ ||
        (pick && (!slot || order.value("slot_id", "") != slot.slot ||
        order.value("station_id", "") != slot.station))) {
        feedback(id, "rejected", "invalid_target");
        return;
      }
      const double x = target.at("x_m"), y = target.at("y_m"), yaw = target.at("yaw_rad");
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
        feedback(id, "rejected", "invalid_target");
        return;
      }
      auto request = std::make_shared<SubmitTask::Request>();
      request->task_id = id;
      request->task_type = pick ? "navigate_and_pick" : "navigate";
      if (pick) request->pick_target_id = slot.object;
      request->x = x;
      request->y = y;
      request->yaw = yaw;
      active_order_ = id;
      active_order_confirmed_ = std::chrono::steady_clock::now();
      submit_task_->async_send_request(request, [this, id](
        rclcpp::Client<SubmitTask>::SharedFuture future)
        {
          if (active_order_ != id) return;
          const auto response = future.get();
          if (!response->accepted && response->status.state.empty()) {
            const auto & reason = response->reason;
            feedback(id, "rejected", reason == "BUSY" ? "busy" :
              reason == "NAV2_UNAVAILABLE" ? "navigation_unavailable" : reason.c_str());
            active_order_.clear();
          } else if (seen_.find(id) == seen_.end()) {
            forwardTaskStatus(response->status);
          }
        });
    } catch (const std::exception & error) {
      if (active_order_ == id) active_order_.clear();
      RCLCPP_WARN(get_logger(), "Order %s rejected: %s", id.c_str(), error.what());
      feedback(id, "rejected", "invalid_order");
    }
  }

  void cancelOrder(const std::string & id, const Json & order)
  {
    const auto correlation = order.find("cancel_id");
    if (correlation == order.end() || !correlation->is_string()) return;
    const auto cancel_id = correlation->get<std::string>();
    static const std::regex valid_id("[A-Za-z0-9_-]{1,64}");
    if (!std::regex_match(cancel_id, valid_id)) return;
    const auto rejected = [this, id, cancel_id](const std::string & reason) {
      queueFeedback({{"robot_id", robot_id_}, {"order_id", id}, {"cancel_id", cancel_id},
        {"status", "cancel_rejected"}, {"reason", reason}, {"timestamp", timestamp()}});
    };

    try {
      const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      if (order.at("expires_at_ms").get<int64_t>() <= now_ms) {
        rejected("expired");
        return;
      }
      if (!accept_orders_ || !cancel_task_->service_is_ready()) {
        rejected(!accept_orders_ ? "orders_disabled" : "task_executor_unavailable");
        return;
      }
      auto request = std::make_shared<CancelTask::Request>();
      request->task_id = id;
      cancel_task_->async_send_request(request, [rejected](
        rclcpp::Client<CancelTask>::SharedFuture future)
        {
          const auto response = future.get();
          if (!response->accepted) rejected(response->reason);
        });
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "Cancel %s rejected: %s", id.c_str(), error.what());
      rejected("cancel_request_failed");
    }
  }

  void observeTask(const TaskStatus::ConstSharedPtr & task)
  {
    last_task_ = task;
    last_task_update_ = std::chrono::steady_clock::now();
    const auto & state = task->state;
    if (state == "WAITING_NAV_ACCEPT" || state == "NAVIGATING" || state == "DOCKING" ||
      state == "PICKING" || state == "CANCELING") {
      if (active_order_.empty() || active_order_ == task->task_id) {
        active_order_ = task->task_id;
        active_order_confirmed_ = last_task_update_;
      }
    }
    forwardTaskStatus(*task);
  }

  void forwardTaskStatus(const TaskStatus & task)
  {
    if (task.task_id != active_order_ || active_order_.empty()) return;
    const auto & id = task.task_id;
    const auto & state = task.state;
    const auto previous = seen_.find(id);
    if (state == "DOCKING" || state == "PICKING") {
      if (previous == seen_.end() || previous->second["reason"] != state ||
        previous->second.value("step", "") != task.step) {
        feedback(id, "executing", state.c_str(), &task);
      }
      return;
    }
    if (state == "NAVIGATING") {
      if (previous == seen_.end()) {
        feedback(id, "accepted", "", &task);
        feedback(id, "executing", "", &task);
      } else if (previous->second["status"] == "canceling") {
        feedback(id, "executing", "nav2_cancel_rejected", &task);
      }
      return;
    }
    if (state == "CANCELING") {
      if (previous == seen_.end() || previous->second["status"] != "canceling") {
        feedback(id, "canceling", "", &task);
      }
      return;
    }
    if (state == "SUCCEEDED") {
      feedback(id, "succeeded", task.detail.c_str(), &task);
    } else if (state == "CANCELED") {
      feedback(id, "canceled", "", &task);
    } else if (state == "FAILED") {
      if (task.detail == "NAV2_REJECTED") {
        feedback(id, "rejected", "nav2_rejected", &task);
      } else {
        feedback(id, "failed", task.detail.empty() ? "nav2_failed" : task.detail.c_str(), &task);
      }
    } else {
      return;
    }
    active_order_.clear();
  }

  static void onDisconnect(mosquitto *, void * userdata, int, const mosquitto_property *)
  {
    auto & node = *static_cast<MqttBridge *>(userdata);
    std::lock_guard lock(node.mqtt_mutex_);
    node.connected_ = false;
    node.mqtt_event_.notify_all();
  }

  static void onPublish(mosquitto *, void * userdata, int mid, int reason, const mosquitto_property *)
  {
    auto & node = *static_cast<MqttBridge *>(userdata);
    std::lock_guard lock(node.mqtt_mutex_);
    if (mid == node.offline_mid_ && reason < 128) {
      node.offline_acked_ = true;
      node.mqtt_event_.notify_all();
    }
  }

  Json pose()
  {
    try {
      const auto transform = tf_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
      const auto age = (now() - rclcpp::Time(transform.header.stamp, get_clock()->get_clock_type())).seconds();
      const auto & p = transform.transform.translation;
      const auto & q = transform.transform.rotation;
      const auto yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
      if (std::abs(age) <= 5.0 && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(yaw)) {
        return {{"frame_id", map_frame_}, {"x_m", p.x}, {"y_m", p.y}, {"yaw_rad", yaw}};
      }
    } catch (const tf2::TransformException &) {
      // Localization may not have started yet.
    }
    return nullptr;
  }

  void publishState()
  {
    std::lock_guard lock(mqtt_mutex_);
    if (!connected_ || stopping_) {
      return;
    }
    const auto age = (now() - battery_stamp_).seconds();
    Json state{
      {"robot_id", robot_id_}, {"timestamp", timestamp()},
      {"battery", age >= 0.0 && age <= 5.0 ? battery_ : Json(nullptr)},
      {"pose", pose()}, {"navigation", navigation_}};
    if (last_task_ && std::chrono::steady_clock::now() - last_task_update_ < 3s) {
      state["task"] = last_task_->task_id.empty() ? Json(nullptr) : Json{
        {"order_id", last_task_->task_id}, {"state", last_task_->state},
        {"detail", last_task_->detail}};
      if (!last_task_->task_id.empty()) {state["task"].update(task_metadata(*last_task_));}
    }
    mosquitto_property * properties = nullptr;
    if (mosquitto_property_add_int32(&properties, MQTT_PROP_MESSAGE_EXPIRY_INTERVAL, 5) ==
        MOSQ_ERR_SUCCESS)
    {
      publish(state_topic_, state.dump(), nullptr, properties);
    }
    mosquitto_property_free_all(&properties);
  }

  bool accept_orders_ = true;
  std::string order_topic_, ack_topic_, active_order_;
  std::deque<std::string> incoming_, pending_feedback_, history_;
  std::unordered_map<std::string, Json> seen_;
  rclcpp::Client<SubmitTask>::SharedPtr submit_task_;
  rclcpp::Client<CancelTask>::SharedPtr cancel_task_;
  TaskStatus::ConstSharedPtr last_task_;
  std::chrono::steady_clock::time_point last_task_update_, active_order_confirmed_;
  rclcpp::Subscription<TaskStatus>::SharedPtr task_status_sub_;
  rclcpp::TimerBase::SharedPtr order_timer_;
  std::string host_;
  int port_;
  bool network_started_ = false;
  std::string robot_id_, state_topic_, connection_topic_, map_frame_, base_frame_;
  Json battery_ = nullptr;
  rclcpp::Time battery_stamp_;
  std::string navigation_ = "unknown";
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  rclcpp::Subscription<Battery>::SharedPtr battery_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr navigation_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<mosquitto, decltype(&mosquitto_destroy)> client_{nullptr, mosquitto_destroy};
  std::mutex mqtt_mutex_;
  std::condition_variable mqtt_event_;
  bool connected_ = false, stopping_ = false, offline_acked_ = false;
  int offline_mid_ = -1;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  const auto library = mosquitto_lib_init();
  try {
    check(library);
    rclcpp::spin(std::make_shared<MqttBridge>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("mqtt_bridge"), "%s", error.what());
    status = 1;
  }
  if (library == MOSQ_ERR_SUCCESS) {
    mosquitto_lib_cleanup();
  }
  rclcpp::shutdown();
  return status;
}
