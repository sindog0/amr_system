#include "robot_manipulation/rack_scene.hpp"
#include <cmath>
#include <stdexcept>

namespace robot_manipulation
{
std::vector<Box> rack_boxes(const Pose & rack, const std::vector<double> & rows)
{
  const double yaw = upright_yaw(rack);
  if (rows.empty() || rows.size() % 6) {throw std::invalid_argument("Invalid rack layout");}
  std::vector<Box> boxes;
  for (size_t i = 0; i < rows.size(); i += 6) {
    Box b{rack, {rows[i + 3], rows[i + 4], rows[i + 5]}};
    for (size_t k = 0; k < 3; ++k) {
      if (!std::isfinite(rows[i + k]) || !std::isfinite(b.size[k]) || b.size[k] <= 0) {
        throw std::invalid_argument("Invalid rack box");
      }
    }
    b.pose.position.x += rows[i] * std::cos(yaw) - rows[i + 1] * std::sin(yaw);
    b.pose.position.y += rows[i] * std::sin(yaw) + rows[i + 1] * std::cos(yaw);
    b.pose.position.z += rows[i + 2];
    boxes.push_back(b);
  }
  return boxes;
}
}
