#include "robot_pose_estimation/pose_filter.hpp"
#include <deque>
#include <geometry_msgs/msg/pose_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Poses = geometry_msgs::msg::PoseArray;
using Pose = geometry_msgs::msg::PoseStamped;

class CartonLocalizer : public rclcpp::Node
{
public:
  CartonLocalizer()
  : Node("carton_localizer"), buffer_(get_clock()), listener_(buffer_)
  {
    const int minimum = declare_parameter("min_points", 40);
    if (minimum < 3) {throw std::invalid_argument("min_points must be at least 3");}
    geometry_.min_points = minimum;
    max_age_ = declare_parameter("max_pose_age_s", 0.5);
    filter_.emplace(carton::FilterOptions{
      declare_parameter("stable_frames", 5),
      declare_parameter("position_spread_m", 0.005),
      declare_parameter("yaw_spread_deg", 3.0),
      declare_parameter("max_frame_gap_s", 0.25), max_age_});
    declare_parameter("target_level", 1);
    geometry_.lower = triple("roi_min", {0.38, -0.48, 0.638});
    geometry_.upper = triple("roi_max", {1.25, 0.48, 0.725});
    geometry_.size = triple("carton_width_depth_height", {0.055, 0.090, 0.070});
    for (int i = 0; i < 3; ++i) {
      if (geometry_.lower[i] >= geometry_.upper[i] || geometry_.size[i] <= 0) {
        throw std::invalid_argument("Invalid ROI or carton dimensions");
      }
    }
    poses_ = create_publisher<Poses>("/perception/cartons", 1);
    stable_ = create_publisher<Pose>("/perception/carton_pose_stable", 1);
    single_ = create_publisher<Pose>("/perception/carton_pose", 1);
    auto qos = rclcpp::SensorDataQoS();
    if (declare_parameter("reliable_cloud", false)) {qos.reliable();}
    sub_ = create_subscription<Cloud>("/wrist_camera/points", qos,
        [this](Cloud::ConstSharedPtr cloud) {
          pending_.push_back(cloud);
          if (pending_.size() > 5) {pending_.pop_front();}
      });
    timer_ = create_wall_timer(100ms, [this]() {process();});
  }

private:
  carton::Point triple(const std::string & key, std::vector<double> defaults)
  {
    const auto v = declare_parameter(key, defaults);
    if (v.size() != 3 || !cv::checkRange(v)) {throw std::invalid_argument(key);}
    return carton::Point(v.data());
  }

  void process()
  {
    // Joint TF may lag depth. Match the acquisition time, never the latest TF.
    for (size_t i = pending_.size(); i-- > 0; ) {
      auto cloud = pending_[i];
      const rclcpp::Time stamp(cloud->header.stamp);
      const auto age = (now() - stamp).seconds();
      if (age < 0 && age > -max_age_) {continue;}
      if (!stamp.nanoseconds() || age < 0 || age > max_age_) {
        pending_.erase(pending_.begin() + i);
        continue;
      }
      tf2::Transform base;
      try {
        tf2::fromMsg(buffer_.lookupTransform(
          "base_footprint", cloud->header.frame_id, stamp).transform, base);
      } catch (const tf2::TransformException &) {
        continue;
      }
      pending_.erase(pending_.begin(), pending_.begin() + i + 1);
      try {
        publish(*cloud, base);
      } catch (const std::exception & e) {
        filter_->reset();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
      }
      return;
    }
  }

  static geometry_msgs::msg::Pose to_pose(const carton::Detection & detection)
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = detection.center[0];
    pose.position.y = detection.center[1];
    pose.position.z = detection.center[2];
    pose.orientation.z = std::sin(detection.yaw / 2);
    pose.orientation.w = std::cos(detection.yaw / 2);
    return pose;
  }

  void publish(const Cloud & cloud, const tf2::Transform & base)
  {
    std::vector<carton::Point> points;
    if (!cloud.data.empty()) {
      points.reserve(cloud.width * cloud.height);
      sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {continue;}
        const auto p = base * tf2::Vector3(*x, *y, *z);
        points.emplace_back(p.x(), p.y(), p.z());
      }
    }
    Poses poses;
    poses.header.frame_id = "base_footprint";
    poses.header.stamp = cloud.header.stamp;
    const int level = get_parameter("target_level").as_int();
    if (level < 1 || level > 3) {return;}
    if (level != level_) {
      filter_->reset();
      level_ = level;
    }
    auto roi = geometry_;
    roi.lower[2] += (level - 1) * 0.20;
    roi.upper[2] += (level - 1) * 0.20;
    const auto candidates = roi.detect(points);
    for (const auto & detection : candidates) {
      poses.poses.push_back(to_pose(detection));
    }
    const auto stable = filter_->update(
      rclcpp::Time(cloud.header.stamp).nanoseconds(), now().nanoseconds(), candidates);
    if (stable) {
      Pose pose;
      pose.header = poses.header;
      pose.pose = to_pose(*stable);
      stable_->publish(pose);
    }
    poses_->publish(poses);
    if (poses.poses.size() == 1) {
      Pose pose;
      pose.header = poses.header;
      pose.pose = poses.poses.front();
      single_->publish(pose);
    }
  }

  int level_ = 1;
  double max_age_;
  std::optional<carton::PoseFilter> filter_;
  rclcpp::Publisher<Pose>::SharedPtr stable_;
  carton::Geometry geometry_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::deque<Cloud::ConstSharedPtr> pending_;
  rclcpp::Subscription<Cloud>::SharedPtr sub_;
  rclcpp::Publisher<Poses>::SharedPtr poses_;
  rclcpp::Publisher<Pose>::SharedPtr single_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CartonLocalizer>());
  rclcpp::shutdown();
}
