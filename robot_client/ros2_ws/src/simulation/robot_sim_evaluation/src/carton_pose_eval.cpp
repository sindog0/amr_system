// Compare stable estimates against timestamped simulator poses without feeding back into perception.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

namespace
{
using Pose = geometry_msgs::msg::PoseStamped;
using Clock = std::chrono::steady_clock;

tf2::Transform transform(const gz::msgs::Pose & pose)
{
  const auto & q = pose.orientation();
  const auto & t = pose.position();
  return tf2::Transform(tf2::Quaternion(q.x(), q.y(), q.z(), q.w()).normalized(),
    tf2::Vector3(t.x(), t.y(), t.z()));
}

struct Sample
{
  int64_t stamp;
  tf2::Transform relative;
};

struct Reference
{
  std::mutex mutex;
  std::deque<Sample> history;

  void record(const gz::msgs::Pose_V & msg, const std::string & id)
  {
    const gz::msgs::Pose * base = nullptr;
    const gz::msgs::Pose * carton = nullptr;
    for (const auto & p : msg.pose()) {
      if (p.name() == "wheeled_robot") {base = &p;}
      if (p.name() == id) {carton = &p;}
    }
    if (!base || !carton) {return;}
    const auto & time = msg.header().stamp();
    const int64_t stamp = time.sec() * 1000000000LL + time.nsec();
    std::lock_guard<std::mutex> lock(mutex);
    if (!history.empty() && stamp < history.back().stamp) {history.clear();}
    history.push_back({stamp, transform(*base).inverse() * transform(*carton)});
    while (stamp - history.front().stamp > 1000000000LL) {history.pop_front();}
  }
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("carton_pose_eval",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
  const auto id = node->declare_parameter("object_id", "rack_b_l01_c02");
  const int64_t count = node->declare_parameter("samples", 10);
  const double timeout = node->declare_parameter("timeout_s", 5.0);
  const double limit_mm = node->declare_parameter("position_limit_mm", 5.0);
  const double limit_deg = node->declare_parameter("yaw_limit_deg", 3.0);
  if (count < 1 || !(timeout > 0 && std::isfinite(timeout)) ||
    !(limit_mm > 0 && limit_deg > 0) || !node->get_parameter("use_sim_time").as_bool())
  {
    RCLCPP_ERROR(node->get_logger(), "Invalid limits or simulation clock disabled");
    return 2;
  }
  auto truth = std::make_shared<Reference>();
  gz::transport::Node transport;
  const std::function<void(const gz::msgs::Pose_V &)> receive =
    [truth, id](const auto & msg) {truth->record(msg, id);};
  if (!transport.Subscribe("/world/factory_map/pose/info", receive)) {
    RCLCPP_ERROR(node->get_logger(), "Gazebo reference subscription failed");
    return 2;
  }

  int64_t n = 0, last = 0;
  double sum_mm = 0, sum_deg = 0, max_mm = 0, max_deg = 0;
  auto progress = Clock::now();
  auto sub = node->create_subscription<Pose>("/perception/carton_pose_stable", 1,
      [&](const Pose & message) {
        const rclcpp::Time stamp(message.header.stamp);
        const auto ns = stamp.nanoseconds();
        const auto age = (node->now() - stamp).seconds();
        RCLCPP_DEBUG(node->get_logger(), "age %.3f stamp %ld", age, ns);
        if (ns <= last || age < 0 || age > 0.5 || message.header.frame_id != "base_footprint") {
          return;
        }
        Sample ref;
        {
          std::lock_guard<std::mutex> lock(truth->mutex);
          const auto & history = truth->history;
          if (history.empty()) {return;}
          const auto nearest = std::min_element(history.begin(), history.end(),
          [ns](const Sample & a, const Sample & b) {
            return std::abs(a.stamp - ns) < std::abs(b.stamp - ns);
          });
          RCLCPP_DEBUG(node->get_logger(), "reference delta %.1f ms, buffer %zu",
          (nearest->stamp - ns) * 1e-6, history.size());
          if (std::abs(nearest->stamp - ns) > 20000000) {return;}
          ref = *nearest;
        }
        tf2::Transform estimate;
        tf2::fromMsg(message.pose, estimate);
        const double mm = (estimate.getOrigin() - ref.relative.getOrigin()).length() * 1000;
      // The carton SDF has depth along +Y. The estimator uses +X into the front face.
        const auto inward = ref.relative.getBasis().getColumn(1);
        const double yaw = tf2::getYaw(estimate.getRotation()) - std::atan2(inward.y(), inward.x());
        const double deg = std::abs(std::atan2(std::sin(yaw), std::cos(yaw))) * 180 / M_PI;
        if (!std::isfinite(mm) || !std::isfinite(deg)) {return;}
        last = ns;
        progress = Clock::now();
        ++n;
        sum_mm += mm;
        sum_deg += deg;
        max_mm = std::max(max_mm, mm);
        max_deg = std::max(max_deg, deg);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok() && n < count) {
    executor.spin_some();
    if (std::chrono::duration<double>(Clock::now() - progress).count() >= timeout) {break;}
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (n < count) {
    RCLCPP_ERROR(node->get_logger(), "Timeout: %ld/%ld matched poses for %s", n, count, id.c_str());
    rclcpp::shutdown();
    return 2;
  }
  const bool pass = max_mm <= limit_mm && max_deg <= limit_deg;
  RCLCPP_INFO(node->get_logger(),
    "%s %s samples=%ld position_mm(mean/max)=%.3f/%.3f yaw_deg(mean/max)=%.3f/%.3f",
    pass ? "PASS" : "FAIL", id.c_str(), n, sum_mm / n, max_mm, sum_deg / n, max_deg);
  rclcpp::shutdown();
  return pass ? 0 : 1;
}
