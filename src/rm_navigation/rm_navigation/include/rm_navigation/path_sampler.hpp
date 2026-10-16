#ifndef RM_NAVIGATION__PATH_SAMPLER_HPP_
#define RM_NAVIGATION__PATH_SAMPLER_HPP_

#include <cstddef>

#include "nav_msgs/msg/path.hpp"

namespace rm_navigation
{

struct PathSamplingOptions
{
  std::size_t point_count{20};
  double corner_angle_threshold_rad{0.3490658503988659};
  double corner_window_distance{0.2};
  double corner_min_separation{0.15};
};

nav_msgs::msg::Path samplePath(
  const nav_msgs::msg::Path & input,
  const PathSamplingOptions & options);

bool pathsDiffer(
  const nav_msgs::msg::Path & lhs,
  const nav_msgs::msg::Path & rhs,
  double position_threshold);

}  // namespace rm_navigation

#endif  // RM_NAVIGATION__PATH_SAMPLER_HPP_
