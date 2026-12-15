#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include "robot_pose_estimation/carton_geometry.hpp"

namespace carton
{
struct FilterOptions
{
  int64_t frames = 5;
  double position_m = 0.005;
  double yaw_deg = 3.0;
  double max_gap_s = 0.25;
  double max_age_s = 0.5;
};

class PoseFilter
{
public:
  explicit PoseFilter(FilterOptions options);
  std::optional<Detection> update(
    int64_t stamp_ns, int64_t now_ns, const std::vector<Detection> & candidates);
  void reset();

private:
  FilterOptions options_;
  int64_t last_stamp_ = 0;
  std::deque<Detection> window_;
};
}
