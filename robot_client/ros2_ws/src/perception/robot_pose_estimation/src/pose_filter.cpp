#include "robot_pose_estimation/pose_filter.hpp"
#include <cmath>
#include <stdexcept>

namespace carton
{
PoseFilter::PoseFilter(FilterOptions options)
: options_(options)
{
  if (options.frames < 2 || !std::isfinite(options.position_m) || options.position_m <= 0 ||
    !(options.yaw_deg > 0 && options.yaw_deg < 180) ||
    !std::isfinite(options.max_age_s) || options.max_age_s <= 0 ||
    !(options.max_gap_s > 0 && options.max_gap_s <= options.max_age_s))
  {
    throw std::invalid_argument("Invalid pose filter limits");
  }
}

void PoseFilter::reset()
{
  window_.clear();
  last_stamp_ = 0;
}

std::optional<Detection> PoseFilter::update(
  int64_t stamp_ns, int64_t now_ns, const std::vector<Detection> & candidates)
{
  if (stamp_ns <= 0 || stamp_ns > now_ns ||
    (now_ns - stamp_ns) * 1e-9 > options_.max_age_s)
  {
    reset();
    return {};
  }
  if (stamp_ns == last_stamp_) {return {};}
  if (stamp_ns < last_stamp_ || (stamp_ns - last_stamp_) * 1e-9 > options_.max_gap_s) {
    reset();
  }
  last_stamp_ = stamp_ns;
  if (candidates.size() != 1 || !cv::checkRange(candidates.front().center) ||
    !std::isfinite(candidates.front().yaw))
  {
    window_.clear();
    return {};
  }

  // Keep the longest consecutive suffix with all pairwise differences within limits.
  const auto & next = candidates.front();
  size_t discard = 0;
  for (size_t i = 0; i < window_.size(); ++i) {
    const auto & previous = window_[i];
    const double angle = std::remainder(next.yaw - previous.yaw, 2 * CV_PI);
    if (cv::norm(next.center - previous.center) > options_.position_m ||
      std::abs(angle) > options_.yaw_deg * CV_PI / 180.0)
    {
      discard = i + 1;
    }
  }
  window_.erase(window_.begin(), window_.begin() + discard);
  window_.push_back(next);
  if (window_.size() < static_cast<size_t>(options_.frames)) {return {};}

  Point sum(0, 0, 0);
  double sine = 0, cosine = 0;
  for (const auto & sample : window_) {
    sum += sample.center;
    sine += std::sin(sample.yaw);
    cosine += std::cos(sample.yaw);
  }
  window_.pop_front();
  return Detection{sum * (1.0 / options_.frames), std::atan2(sine, cosine)};
}
}
