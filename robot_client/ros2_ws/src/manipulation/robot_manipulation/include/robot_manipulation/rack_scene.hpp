#pragma once
#include "robot_manipulation/grasp_generator.hpp"
#include <vector>

namespace robot_manipulation
{
struct Box
{
  Pose pose;
  std::array<double, 3> size;
};
std::vector<Box> rack_boxes(const Pose & rack, const std::vector<double> & rows);
}
