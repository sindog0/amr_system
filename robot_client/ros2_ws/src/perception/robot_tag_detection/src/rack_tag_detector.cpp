#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include "tag_corners.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

using namespace std::chrono_literals;
using Pose = geometry_msgs::msg::PoseStamped;
using Info = sensor_msgs::msg::CameraInfo;
using Image = sensor_msgs::msg::Image;

class RackTagDetector : public rclcpp::Node
{
public:
  RackTagDetector()
  : Node("rack_tag_detector"), buffer_(get_clock()), listener_(buffer_)
  {
    declare_parameter("target_tag", 12);
    params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    info_sub_ = create_subscription<Info>("/camera/camera_info", qos,
        [this](Info::ConstSharedPtr info) {info_ = info;});
    image_sub_ = create_subscription<Image>("/camera/image_raw", qos,
        [this](Image::ConstSharedPtr image) {
          try {
            detect(image);
          } catch (const std::exception & e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
          }
      });
    for (int id = 8; id <= 16; ++id) {
      refs_[id - 8] = create_publisher<Pose>("/rack_tags/tag_" + std::to_string(id) + "/reference_pose", 1);
    }
    rack_ = create_publisher<Pose>("/rack_b/reference_pose", 1);
    pub_ = create_publisher<Pose>("/rack_b/dock_pose", 10);
    timer_ = create_wall_timer(40ms, [this]() {publish_pending();});
  }

private:
  void detect(const Image::ConstSharedPtr & image)
  {
    if (!info_ || info_->width != image->width || info_->height != image->height) {return;}
    const auto stamp = rclcpp::Time(image->header.stamp).nanoseconds();
    if (!stamp || (stamp >= last_ && stamp - last_ < 80000000)) {return;}
    last_ = stamp;
    auto gray = cv_bridge::toCvShare(image, "mono8");
    const int tag_id = get_parameter("target_tag").as_int();
    if (tag_id < 8 || tag_id > 16) {return;}
    if (tag_id != selected_) {
      pending_.clear();
      selected_ = tag_id;
    }
    const auto pixels = rack_tag_corners(gray->image, dictionary_, params_, tag_id);
    if (pixels.size() != 4) {return;}
    cv::Matx33d camera(info_->k.data());
    if (!cv::checkRange(camera) || camera(0, 0) <= 0 || camera(1, 1) <= 0) {return;}
    constexpr double h = 0.075;
    const std::vector<cv::Point3d> square{{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
    cv::Vec3d r, t;
    if (!cv::solvePnP(square, pixels, camera, info_->d, r, t, false, cv::SOLVEPNP_IPPE_SQUARE) ||
      !(t[2] > 0.15 && t[2] < 3.0)) {return;}
    std::vector<cv::Point2d> projected;
    cv::projectPoints(square, r, t, camera, info_->d, projected);
    for (size_t i = 0; i < 4; ++i) {
      if (!(cv::norm(projected[i] - pixels[i]) <= 2.5)) {return;}
    }
    cv::Matx33d rotation;
    cv::Rodrigues(r, rotation);
    // Negative tag normal in camera_link (optical Z, -X, -Y).
    if (!(-rotation(2, 2) >= 0.5)) {return;}
    const double yaw = std::atan2(rotation(0, 2), -rotation(2, 2));
    Pose pose;
    pose.header.frame_id = "camera_link";
    pose.header.stamp = image->header.stamp;
    pose.pose.position.x = t[2];
    pose.pose.position.y = -t[0];
    pose.pose.position.z = -t[1];
    pose.pose.orientation.z = std::sin(yaw / 2);
    pose.pose.orientation.w = std::cos(yaw / 2);
    // The front camera is rigidly attached. Project the selected tag to the floor,
    // with +X pointing into the rack. Docking still uses its own odom TF queue.
    try {
      Pose rack;
      tf2::doTransform(pose, rack, buffer_.lookupTransform(
        "base_footprint", pose.header.frame_id, rclcpp::Time(pose.header.stamp)));
      rack.header.stamp = pose.header.stamp;
      rack.pose.position.z = 0;
      refs_[tag_id - 8]->publish(rack);
      if (tag_id == 12) {rack_->publish(rack);}
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
    }
    pose.pose.position.x -= 0.74 * std::cos(yaw);
    pose.pose.position.y -= 0.74 * std::sin(yaw);
    pending_.push_back(pose);
    if (pending_.size() > 8) {pending_.pop_front();}
  }

  void publish_pending()
  {
    for (size_t i = pending_.size(); i-- > 0; ) {
      const auto & pose = pending_[i];
      const rclcpp::Time stamp(pose.header.stamp);
      const auto age = (now() - stamp).seconds();
      if (age < 0 || age > 0.5) {
        pending_.erase(pending_.begin() + i);
        continue;
      }
      Pose dock;
      try {
        tf2::doTransform(pose, dock, buffer_.lookupTransform("odom", pose.header.frame_id, stamp));
      } catch (const tf2::TransformException &) {
        continue;
      }
      dock.header.stamp = pose.header.stamp;
      dock.pose.position.z = 0;
      pub_->publish(dock);
      pending_.erase(pending_.begin(), pending_.begin() + i + 1);
      return;
    }
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  cv::Ptr<cv::aruco::Dictionary> dictionary_ =
    cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  cv::Ptr<cv::aruco::DetectorParameters> params_ = cv::aruco::DetectorParameters::create();
  int selected_ = 12;
  std::array<rclcpp::Publisher<Pose>::SharedPtr, 9> refs_;
  int64_t last_ = 0;
  std::deque<Pose> pending_;
  Info::ConstSharedPtr info_;
  rclcpp::Subscription<Info>::SharedPtr info_sub_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
  rclcpp::Publisher<Pose>::SharedPtr pub_, rack_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RackTagDetector>());
  rclcpp::shutdown();
}
