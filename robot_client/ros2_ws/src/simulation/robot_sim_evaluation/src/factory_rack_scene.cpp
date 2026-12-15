#include "robot_sim_evaluation/factory_rack_scene.hpp"

#include <chrono>
#include <cmath>
#include <future>
#include <sstream>
#include <stdexcept>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tinyxml2.h>

namespace robot_sim_evaluation
{
namespace
{
using namespace std::chrono_literals;
using CollisionObject = moveit_msgs::msg::CollisionObject;
using tinyxml2::XMLElement;

tf2::Transform read_pose(const XMLElement & element)
{
  const auto * pose = element.FirstChildElement("pose");
  if (!pose) {
    return tf2::Transform::getIdentity();
  }
  if (pose->Attribute("relative_to") || !pose->GetText()) {
    throw std::runtime_error("Unsupported rack pose in factory SDF");
  }
  double x, y, z, roll, pitch, yaw;
  std::istringstream values(pose->GetText());
  if (!(values >> x >> y >> z >> roll >> pitch >> yaw)) {
    throw std::runtime_error("Invalid rack pose in factory SDF");
  }
  tf2::Quaternion rotation;
  rotation.setRPY(roll, pitch, yaw);
  return tf2::Transform(rotation, tf2::Vector3(x, y, z));
}

const XMLElement & child(const XMLElement & parent, const char * name)
{
  const auto * element = parent.FirstChildElement(name);
  if (!element) {
    throw std::runtime_error(std::string("Missing factory SDF element: ") + name);
  }
  return *element;
}

std::vector<CollisionObject> read_racks(const tf2::Transform & base_from_world)
{
  const auto path = ament_index_cpp::get_package_share_directory("factory_simulation") +
    "/worlds/factory_map.sdf";
  tinyxml2::XMLDocument sdf;
  if (sdf.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS || !sdf.RootElement()) {
    throw std::runtime_error("Cannot load factory SDF: " + path);
  }

  std::vector<CollisionObject> racks;
  const auto & world = child(*sdf.RootElement(), "world");
  for (auto * model = world.FirstChildElement("model"); model;
    model = model->NextSiblingElement("model"))
  {
    const auto * name = model->Attribute("name");
    if (!name || std::string(name).compare(0, 5, "rack_") != 0) {
      continue;
    }
    const auto * static_element = model->FirstChildElement("static");
    if (!static_element || !static_element->BoolText()) {
      continue;
    }

    CollisionObject rack;
    rack.id = std::string("pick_factory_") + name;
    rack.header.frame_id = "base_footprint";
    tf2::toMsg(base_from_world * read_pose(*model), rack.pose);
    rack.operation = CollisionObject::ADD;

    for (auto * link = model->FirstChildElement("link"); link;
      link = link->NextSiblingElement("link"))
    {
      const auto rack_from_link = read_pose(*link);
      for (auto * collision = link->FirstChildElement("collision"); collision;
        collision = collision->NextSiblingElement("collision"))
      {
        const auto & size = child(child(child(*collision, "geometry"), "box"), "size");
        shape_msgs::msg::SolidPrimitive box;
        box.type = shape_msgs::msg::SolidPrimitive::BOX;
        box.dimensions.resize(3);
        std::istringstream values(size.GetText() ? size.GetText() : "");
        for (auto & dimension : box.dimensions) {
          if (!(values >> dimension) || !std::isfinite(dimension) || dimension <= 0.0) {
            throw std::runtime_error("Invalid rack collision box in factory SDF");
          }
        }
        geometry_msgs::msg::Pose pose;
        tf2::toMsg(rack_from_link * read_pose(*collision), pose);
        rack.primitives.push_back(box);
        rack.primitive_poses.push_back(pose);
      }
    }
    if (rack.primitives.empty()) {
      throw std::runtime_error(rack.id + " has no collision boxes");
    }
    racks.push_back(rack);
  }
  if (racks.empty()) {
    throw std::runtime_error("No factory racks found in " + path);
  }
  return racks;
}
}  // namespace

FactoryRackScene::FactoryRackScene(const rclcpp::Node::SharedPtr & node)
: node_(node),
  client_(node->create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene"))
{}

void FactoryRackScene::load()
{
  // Put the one-shot subscription in a group owned by its wait set.
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  auto subscription = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/sim/odom", rclcpp::SensorDataQoS(), [](nav_msgs::msg::Odometry::ConstSharedPtr) {}, options);
  nav_msgs::msg::Odometry odom;
  if (!rclcpp::wait_for_message(odom, subscription, node_->get_node_base_interface()->get_context(),
      3s))
  {
    throw std::runtime_error("No Gazebo base pose on /sim/odom");
  }
  if (odom.child_frame_id != "base_footprint") {
    throw std::runtime_error("Unexpected base frame on /sim/odom: " + odom.child_frame_id);
  }
  const auto & twist = odom.twist.twist;
  if (std::hypot(twist.linear.x, twist.linear.y) > 0.01 || std::abs(twist.angular.z) > 0.02) {
    throw std::runtime_error("Stop the base before loading rack geometry");
  }

  // Gazebo's odometry publisher reports the model pose in the world at the
  // base_footprint origin, independently of the AMCL estimate.
  tf2::Transform world_from_base;
  tf2::fromMsg(odom.pose.pose, world_from_base);
  racks_ = read_racks(world_from_base.inverse());
  apply(racks_);
  RCLCPP_INFO(node_->get_logger(), "Loaded %zu factory racks into MoveIt", racks_.size());
}

void FactoryRackScene::apply(const std::vector<CollisionObject> & objects)
{
  if (!client_->wait_for_service(3s)) {
    throw std::runtime_error("MoveIt /apply_planning_scene is unavailable");
  }
  auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
  request->scene.is_diff = true;
  request->scene.robot_state.is_diff = true;
  request->scene.world.collision_objects = objects;
  auto pending = client_->async_send_request(request);
  if (pending.wait_for(3s) != std::future_status::ready) {
    client_->remove_pending_request(pending);
    throw std::runtime_error("Timed out updating factory racks in MoveIt");
  }
  if (!pending.get()->success) {
    throw std::runtime_error("MoveIt rejected the factory rack scene update");
  }
}

FactoryRackScene::~FactoryRackScene()
{
  if (racks_.empty() || !rclcpp::ok()) {
    return;
  }
  try {
    std::vector<CollisionObject> removal;
    for (const auto & rack : racks_) {
      CollisionObject object;
      object.id = rack.id;
      object.header.frame_id = rack.header.frame_id;
      object.operation = CollisionObject::REMOVE;
      removal.push_back(object);
    }
    apply(removal);
  } catch (const std::exception & error) {
    RCLCPP_WARN(node_->get_logger(), "Could not remove temporary rack geometry: %s", error.what());
  }
}
}  // namespace robot_sim_evaluation
