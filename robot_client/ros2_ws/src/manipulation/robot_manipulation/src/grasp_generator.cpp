#include "robot_manipulation/grasp_generator.hpp"
#include <cmath>
#include <stdexcept>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

namespace robot_manipulation
{
double upright_yaw(const Pose & pose)
{
  tf2::Quaternion q;
  tf2::fromMsg(pose.orientation, q);
  const auto & p = pose.position;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !(std::abs(q.length2() - 1) < 1e-4) || std::hypot(q.x(), q.y()) > 0.01)
  {
    throw std::invalid_argument("Expected finite upright pose");
  }
  return tf2::getYaw(q);
}

Targets generate_grasp(const Pose & carton, const GraspConfig & c)
{
  if (!(c.tool > 0 && c.approach > 0 && c.lift > 0 && c.retreat > 0) ||
    !std::isfinite(c.tool + c.height + c.approach + c.lift + c.retreat))
  {
    throw std::invalid_argument("Invalid grasp offsets");
  }
  const double yaw = upright_yaw(carton);
  tf2::Quaternion rotation;
  rotation.setRPY(0, 0, yaw);
  // Tool +Z approaches the face, +X closes across its width and +Y points up.
  const auto orientation = tf2::toMsg(rotation * tf2::Quaternion(0.5, 0.5, 0.5, 0.5));
  auto target = [&](double back, double up) {
      Pose p = carton;
      p.position.x -= (c.tool + back) * std::cos(yaw);
      p.position.y -= (c.tool + back) * std::sin(yaw);
      p.position.z += c.height + up;
      p.orientation = orientation;
      return p;
    };
  return {target(c.approach, 0), target(0, 0), target(0, c.lift), target(c.retreat, c.lift)};
}
}
