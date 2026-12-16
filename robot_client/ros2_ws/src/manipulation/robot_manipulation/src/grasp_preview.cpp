#include "robot_manipulation/grasp_planner.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <cmath>

namespace robot_manipulation
{
using Stamped = geometry_msgs::msg::PoseStamped;
using Joints = sensor_msgs::msg::JointState;
using Trigger = std_srvs::srv::Trigger;
using Markers = visualization_msgs::msg::MarkerArray;
using Marker = visualization_msgs::msg::Marker;
using Display = moveit_msgs::msg::DisplayTrajectory;
using Poses = geometry_msgs::msg::PoseArray;

struct Snapshot
{
  Box carton;
  Targets targets;
  std::vector<Box> rack;
};

class Preview : public rclcpp::Node
{
public:
  Preview()
  : Node("grasp_preview",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    config_ = {value("tool_offset"), value("height_offset"), value("approach"),
      value("lift"), value("retreat")};
    grip_ = value("grip_rad");
    if (!(grip_ > 0 && grip_ <= 0.8)) {throw std::invalid_argument("Invalid grip_rad");}
    rows_ = get_parameter("rack_boxes").as_double_array();
    const auto dims = get_parameter("carton_depth_width_height").as_double_array();
    if (dims.size() != 3) {throw std::invalid_argument("Expected three carton dimensions");}
    for (size_t i = 0; i < 3; ++i) {
      if (!std::isfinite(dims[i]) || dims[i] <= 0) {throw std::invalid_argument("Invalid carton");}
      dims_[i] = dims[i];
    }
    carton_sub_ = create_subscription<Stamped>("/perception/carton_pose_stable", 1,
        [this](Stamped::ConstSharedPtr p) {carton_ = p;});
    rack_sub_ = create_subscription<Stamped>("/rack_b/reference_pose", 1,
        [this](Stamped::ConstSharedPtr p) {rack_ = p;});
    joints_sub_ = create_subscription<Joints>("/joint_states", rclcpp::SensorDataQoS().keep_last(1),
        [this](Joints::ConstSharedPtr p) {joints_ = p;});
    markers_ = create_publisher<Markers>("~/markers", 1);
    targets_ = create_publisher<Poses>("~/targets", 1);
    path_ = create_publisher<Display>("~/trajectory", 1);
    timer_ = create_wall_timer(std::chrono::milliseconds(150), [this]() {
          try {
            const auto s = snapshot();
            show(s);
            if (!pending_) {return;}
            if (!joints_ || !fresh(joints_->header.stamp)) {
              throw std::runtime_error("Stale joints");
            }
            try {
              auto path = preview_plan(shared_from_this(), *joints_, s.targets, s.rack, s.carton,
              grip_);
              path_->publish(path);
              finish(true,
              "Pregrasp planned, approach/lift/retreat 100%, closure checked. Preview only.");
            } catch (const std::exception & e) {
              finish(false, e.what());
            }
          } catch (const std::exception & e) {
            if (pending_ && std::chrono::steady_clock::now() >= deadline_) {
              finish(false, e.what());
            }
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
          }
    });
    // Defer the response while the executor receives a synchronized snapshot.
    service_ = create_service<Trigger>("~/plan",
        [this](std::shared_ptr<rmw_request_id_t> id, Trigger::Request::SharedPtr) {
          if (pending_) {
            Trigger::Response busy;
            busy.message = "A preview is already pending";
            service_->send_response(*id, busy);
            return;
          }
          pending_ = id;
          deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      });
  }

private:
  void finish(bool success, const std::string & message)
  {
    Trigger::Response reply;
    reply.success = success;
    reply.message = message;
    RCLCPP_INFO(get_logger(), "%s", message.c_str());
    service_->send_response(*pending_, reply);
    pending_.reset();
  }

  double value(const char * key) {return get_parameter(key).as_double();}
  bool fresh(const rclcpp::Time & stamp)
  {
    const double age = (now() - stamp).seconds();
    return stamp.nanoseconds() > 0 && age >= 0 && age <= 0.5;
  }
  Snapshot snapshot()
  {
    if (!carton_ || !fresh(carton_->header.stamp)) {
      throw std::runtime_error("No fresh stable carton");
    }
    if (!rack_ || !fresh(rack_->header.stamp)) {throw std::runtime_error("No fresh rack tag");}
    if (carton_->header.frame_id != "base_footprint" ||
      rack_->header.frame_id != "base_footprint" ||
      std::abs((rclcpp::Time(carton_->header.stamp) -
      rclcpp::Time(rack_->header.stamp)).seconds()) > 0.25)
    {
      throw std::runtime_error("Frame or timestamp mismatch");
    }
    return {{carton_->pose, dims_}, generate_grasp(carton_->pose, config_),
      rack_boxes(rack_->pose, rows_)};
  }

  void show(const Snapshot & s)
  {
    Poses poses;
    poses.header = carton_->header;
    poses.poses.assign(s.targets.begin(), s.targets.end());
    targets_->publish(poses);
    Markers out;
    auto add = [&](const Pose & pose, int type, std::array<double, 3> size,
      std::array<float, 3> rgb, float alpha) -> Marker & {
        auto & m = out.markers.emplace_back();
        m.header = poses.header;
        m.ns = "preview";
        m.id = out.markers.size();
        m.type = type;
        m.pose = pose;
        m.scale.x = size[0]; m.scale.y = size[1]; m.scale.z = size[2];
        m.color.r = rgb[0]; m.color.g = rgb[1]; m.color.b = rgb[2]; m.color.a = alpha;
        m.lifetime = rclcpp::Duration::from_seconds(0.5);
        return m;
      };
    for (const auto & b : s.rack) {add(b.pose, Marker::CUBE, b.size, {0.55, 0.6, 0.65}, 0.35);}
    add(s.carton.pose, Marker::CUBE, s.carton.size, {0.1, 1, 0.25}, 0.75);
    const std::array<float, 3> colors[] = {{0, 0.5, 1}, {1, 0.1, 0.1}, {1, 0.9, 0}, {0.8, 0.2, 1}};
    const char * labels[] = {"PreGrasp", "Grasp", "Lift", "Retreat"};
    for (size_t i = 0; i < 4; ++i) {
      const auto & p = s.targets[i];
      add(p, Marker::SPHERE, {0.014, 0.014, 0.014}, colors[i], 1);
      auto & arrow = add(p, Marker::ARROW, {0.004, 0.009, 0.012}, colors[i], 1);
      arrow.points.resize(2);
      arrow.points[1].z = 0.055;
      auto label = p;
      label.position.z += i < 2 ? -0.022 : 0.022;
      add(label, Marker::TEXT_VIEW_FACING, {0, 0, 0.013}, colors[i], 1).text = labels[i];
    }
    markers_->publish(out);
  }
  std::shared_ptr<rmw_request_id_t> pending_;
  std::chrono::steady_clock::time_point deadline_;
  GraspConfig config_;
  double grip_;
  std::array<double, 3> dims_;
  std::vector<double> rows_;
  Stamped::ConstSharedPtr carton_, rack_;
  Joints::ConstSharedPtr joints_;
  rclcpp::Subscription<Stamped>::SharedPtr carton_sub_, rack_sub_;
  rclcpp::Subscription<Joints>::SharedPtr joints_sub_;
  rclcpp::Publisher<Markers>::SharedPtr markers_;
  rclcpp::Publisher<Poses>::SharedPtr targets_;
  rclcpp::Publisher<Display>::SharedPtr path_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<Trigger>::SharedPtr service_;
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_manipulation::Preview>());
  rclcpp::shutdown();
}
