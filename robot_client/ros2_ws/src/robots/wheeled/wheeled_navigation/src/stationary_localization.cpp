#include <algorithm>
#include <array>
#include <chrono>
#include <limits>
#include <vector>
#include <cmath>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/empty.hpp"

using namespace std::chrono_literals;

class StationaryLocalization final : public rclcpp::Node
{
public:
  StationaryLocalization() : Node("stationary_localization"), tf_(get_clock()), listener_(tf_)
  {
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odometry/filtered");
    correction_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 1);
    map_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) { setMap(std::move(msg)); });
    scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { last_scan_ = std::move(msg); });
    update_ = create_client<std_srvs::srv::Empty>("/request_nomotion_update");
    odom_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const auto stamp = now();
        if (last_odom_ && ((stamp - *last_odom_).seconds() > 1.0 || stamp < *last_odom_)) {
          stopped_since_.reset();
          updates_ = 0;
          corrected_ = false;
        }
        last_odom_ = stamp;
        const auto & twist = msg->twist.twist;
        if (std::hypot(twist.linear.x, twist.linear.y) > 0.025 ||
            std::abs(twist.angular.z) > 0.05)
        {
          stopped_since_.reset();
          updates_ = 0;
          corrected_ = false;
        } else if (!stopped_since_) {
          stopped_since_ = stamp;
        }
      });
    initial_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", rclcpp::QoS(1),
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr) {
        stopped_since_.reset();
        updates_ = 0;
      });
    timer_ = create_wall_timer(1s, [this]() { tick(); });
  }

private:
  void tick()
  {
    using Client = rclcpp::Client<std_srvs::srv::Empty>;
    if (pending_) {
      if (std::chrono::steady_clock::now() < request_deadline_) return;
      update_->remove_pending_request(*pending_);
      pending_.reset();
    }
    const auto stamp = now();
    if (!stopped_since_ || !last_odom_ || (stamp - *last_odom_).seconds() > 0.5 ||
        (stamp - *stopped_since_).seconds() < 1.0 || updates_ >= 12 ||
        (last_update_ && (stamp - *last_update_).seconds() < 0.8 && stamp >= *last_update_) ||
        !update_->service_is_ready())
    {
      return;
    }
    ++updates_;
    if (updates_ >= 3 && !corrected_ && correctOverlappingPose()) {
      corrected_ = true;
      return;
    }
    last_update_ = stamp;
    request_deadline_ = std::chrono::steady_clock::now() + 2s;
    pending_ = update_->async_send_request(
      std::make_shared<std_srvs::srv::Empty::Request>(),
      [this](Client::SharedFuture) { pending_.reset(); }).request_id;
  }

  struct PlanarPose {double x, y, yaw;};

  template<typename Quaternion>
  static double yaw(const Quaternion & q)
  {
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  }

  void setMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr message)
  {
    const int w = message->info.width, h = message->info.height;
    const double resolution = message->info.resolution;
    if (w <= 0 || h <= 0 || resolution <= 0 || message->header.frame_id != "map" ||
        std::abs(yaw(message->info.origin.orientation)) > 1e-6 ||
        message->data.size() != std::size_t(w) * h) return;
    grid_ = std::move(message);
    distances_.assign(grid_->data.size(), 0.30);
    for (std::size_t i = 0; i < distances_.size(); ++i) {
      if (grid_->data[i] >= 65) distances_[i] = 0.0;
    }
    // Two-pass chamfer distance field for the local scan matcher.
    for (int dir : {1, -1}) {
      for (int r = dir > 0 ? 0 : h - 1; r >= 0 && r < h; r += dir) {
        for (int c = dir > 0 ? 0 : w - 1; c >= 0 && c < w; c += dir) {
          auto & value = distances_[std::size_t(r) * w + c];
          for (const auto & move : std::array<std::array<int, 2>, 4>{
              {{{-dir, 0}}, {{0, -dir}}, {{-dir, -dir}}, {{dir, -dir}}}})
          {
            const int x = c + move[0], y = r + move[1];
            if (x < 0 || y < 0 || x >= w || y >= h) continue;
            value = std::min(value, distances_[std::size_t(y) * w + x] +
              resolution * (move[0] && move[1] ? std::sqrt(2.0) : 1.0));
          }
        }
      }
    }
  }

  std::size_t cell(double x, double y) const
  {
    const auto & info = grid_->info;
    const double col = std::floor((x - info.origin.position.x) / info.resolution);
    const double row = std::floor((y - info.origin.position.y) / info.resolution);
    if (col < 0 || row < 0 || col >= info.width || row >= info.height) return grid_->data.size();
    return std::size_t(row) * info.width + std::size_t(col);
  }

  bool footprintClear(const PlanarPose & pose) const
  {
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    // The recovery profile uses the padded Gen3 navigation footprint.
    for (int y = -9; y <= 9; ++y) {
      for (int x = -11; x <= 11; ++x) {
        const double px = 0.42 * x / 11, py = 0.355 * y / 9;
        const auto i = cell(pose.x + c * px - s * py, pose.y + s * px + c * py);
        if (i >= grid_->data.size() || grid_->data[i] < 0 || grid_->data[i] >= 65) return false;
      }
    }
    return true;
  }

  using ScanPoints = std::vector<std::array<double, 2>>;
  std::pair<double, int> score(const PlanarPose & pose, const ScanPoints & points) const
  {
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    int matches = 0;
    double sum = 0;
    for (const auto & [x, y] : points) {
      const auto i = cell(pose.x + c*x - s*y, pose.y + s*x + c*y);
      const double distance = i < distances_.size() ? distances_[i] : 0.30;
      sum += distance;
      if (distance <= 0.10) ++matches;
    }
    return {sum / points.size(), matches};
  }

  bool correctOverlappingPose()
  {
    if (!grid_ || !last_scan_) return false;
    const auto scan_age = (now() - rclcpp::Time(last_scan_->header.stamp, get_clock()->get_clock_type())).seconds();
    if (scan_age < 0 || scan_age > 0.5) return false;
    try {
      const auto base = tf_.lookupTransform("map", "base_footprint", tf2::TimePointZero).transform;
      const PlanarPose start{base.translation.x, base.translation.y, yaw(base.rotation)};
      if (footprintClear(start)) return false;
      const auto laser = tf_.lookupTransform(
        "base_footprint", last_scan_->header.frame_id, tf2::TimePointZero).transform;
      ScanPoints points;
      for (std::size_t i = 0; i < last_scan_->ranges.size(); i += 3) {
        const double range = last_scan_->ranges[i];
        if (!std::isfinite(range) || range < std::max(0.35f, last_scan_->range_min) ||
            range >= std::min(8.0f, last_scan_->range_max)) continue;
        const double angle = last_scan_->angle_min + i * last_scan_->angle_increment + yaw(laser.rotation);
        points.push_back({laser.translation.x + range*std::cos(angle),
          laser.translation.y + range*std::sin(angle)});
      }
      if (points.size() < 30) return false;
      const auto [baseline, baseline_matches] = score(start, points);
      (void)baseline_matches;
      std::optional<PlanarPose> best;
      double best_score = baseline - 0.015;
      for (int dx = -7; dx <= 7; ++dx) {
        for (int dy = -7; dy <= 7; ++dy) {
          const double shift = 0.05 * std::hypot(dx, dy);
          if (shift > 0.35) continue;
          for (int da = -3; da <= 3; ++da) {
            const PlanarPose candidate{start.x + 0.05*dx, start.y + 0.05*dy, start.yaw + 0.05*da};
            const auto [error, matches] = score(candidate, points);
            const double weighted = error + 0.02*shift;
            if (weighted < best_score && matches >= 0.6*points.size() &&
                footprintClear(candidate))
            {
              best = candidate;
              best_score = weighted;
            }
          }
        }
      }
      if (!best) return false;
      geometry_msgs::msg::PoseWithCovarianceStamped correction;
      correction.header.frame_id = "map";
      correction.header.stamp = now();
      correction.pose.pose.position.x = best->x;
      correction.pose.pose.position.y = best->y;
      correction.pose.pose.orientation.z = std::sin(best->yaw/2);
      correction.pose.pose.orientation.w = std::cos(best->yaw/2);
      correction.pose.covariance[0] = correction.pose.covariance[7] = 0.0025;
      correction.pose.covariance[35] = 0.0025;
      correction_->publish(correction);
      RCLCPP_INFO(get_logger(), "Refined stationary pose near wall: (%.2f, %.2f) to (%.2f, %.2f)",
        start.x, start.y, best->x, best->y);
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr last_scan_;
  std::vector<double> distances_;
  bool corrected_ = false;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr correction_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  std::optional<rclcpp::Time> last_odom_, stopped_since_, last_update_;
  std::optional<int64_t> pending_;
  std::chrono::steady_clock::time_point request_deadline_;
  int updates_ = 0;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr update_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StationaryLocalization>());
  rclcpp::shutdown();
}
