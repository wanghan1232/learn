#include "rm_navigation/path_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/quaternion.hpp"

namespace rm_navigation
{
namespace
{

constexpr double kEpsilon = 1e-9;

struct CornerCandidate
{
  double distance;
  double angle;
};

double planarDistance(
  const geometry_msgs::msg::Point & lhs,
  const geometry_msgs::msg::Point & rhs)
{
  return std::hypot(lhs.x - rhs.x, lhs.y - rhs.y);
}

std::vector<double> cumulativeDistances(const nav_msgs::msg::Path & path)
{
  std::vector<double> distances(path.poses.size(), 0.0);
  for (std::size_t index = 1; index < path.poses.size(); ++index) {
    distances[index] = distances[index - 1] + planarDistance(
      path.poses[index - 1].pose.position,
      path.poses[index].pose.position);
  }
  return distances;
}

geometry_msgs::msg::Point interpolatePoint(
  const nav_msgs::msg::Path & path,
  const std::vector<double> & cumulative,
  double distance)
{
  if (distance <= 0.0) {
    return path.poses.front().pose.position;
  }
  if (distance >= cumulative.back()) {
    return path.poses.back().pose.position;
  }

  const auto upper = std::upper_bound(cumulative.begin(), cumulative.end(), distance);
  const std::size_t upper_index = static_cast<std::size_t>(
    std::distance(cumulative.begin(), upper));
  const std::size_t lower_index = upper_index - 1;
  const double segment_length = cumulative[upper_index] - cumulative[lower_index];

  if (segment_length <= kEpsilon) {
    return path.poses[upper_index].pose.position;
  }

  const double ratio = (distance - cumulative[lower_index]) / segment_length;
  const auto & from = path.poses[lower_index].pose.position;
  const auto & to = path.poses[upper_index].pose.position;

  geometry_msgs::msg::Point result;
  result.x = from.x + ratio * (to.x - from.x);
  result.y = from.y + ratio * (to.y - from.y);
  result.z = from.z + ratio * (to.z - from.z);
  return result;
}

std::vector<double> detectCornerDistances(
  const nav_msgs::msg::Path & path,
  const std::vector<double> & cumulative,
  const PathSamplingOptions & options)
{
  std::vector<CornerCandidate> candidates;
  const double total_length = cumulative.back();

  for (std::size_t index = 1; index + 1 < path.poses.size(); ++index) {
    const double distance = cumulative[index];
    const double window = std::min(
      options.corner_window_distance,
      std::min(distance, total_length - distance));
    if (window <= kEpsilon) {
      continue;
    }

    const auto before = interpolatePoint(path, cumulative, distance - window);
    const auto after = interpolatePoint(path, cumulative, distance + window);
    const auto & current = path.poses[index].pose.position;

    const double incoming_x = current.x - before.x;
    const double incoming_y = current.y - before.y;
    const double outgoing_x = after.x - current.x;
    const double outgoing_y = after.y - current.y;
    const double incoming_length = std::hypot(incoming_x, incoming_y);
    const double outgoing_length = std::hypot(outgoing_x, outgoing_y);
    if (incoming_length <= kEpsilon || outgoing_length <= kEpsilon) {
      continue;
    }

    const double cosine = std::clamp(
      (incoming_x * outgoing_x + incoming_y * outgoing_y) /
      (incoming_length * outgoing_length),
      -1.0, 1.0);
    const double angle = std::acos(cosine);
    if (angle >= options.corner_angle_threshold_rad) {
      candidates.push_back({distance, angle});
    }
  }

  std::sort(
    candidates.begin(), candidates.end(),
    [](const CornerCandidate & lhs, const CornerCandidate & rhs) {
      return lhs.angle > rhs.angle;
    });

  std::vector<double> selected;
  const std::size_t maximum_corner_count = options.point_count > 2 ?
    options.point_count - 2 : 0;
  for (const auto & candidate : candidates) {
    const bool separated = std::all_of(
      selected.begin(), selected.end(),
      [&candidate, &options](double selected_distance) {
        return std::abs(candidate.distance - selected_distance) >=
        options.corner_min_separation;
      });
    if (separated) {
      selected.push_back(candidate.distance);
      if (selected.size() == maximum_corner_count) {
        break;
      }
    }
  }

  std::sort(selected.begin(), selected.end());
  return selected;
}

std::vector<double> allocateSampleDistances(
  double total_length,
  const std::vector<double> & corner_distances,
  std::size_t point_count)
{
  std::vector<double> anchors;
  anchors.reserve(corner_distances.size() + 2);
  anchors.push_back(0.0);
  anchors.insert(anchors.end(), corner_distances.begin(), corner_distances.end());
  anchors.push_back(total_length);

  const std::size_t remaining_count = point_count - anchors.size();
  const std::size_t interval_count = anchors.size() - 1;
  std::vector<std::size_t> allocation(interval_count, 0);
  std::vector<std::pair<double, std::size_t>> fractional_parts;
  fractional_parts.reserve(interval_count);

  std::size_t allocated = 0;
  for (std::size_t index = 0; index < interval_count; ++index) {
    const double interval_length = anchors[index + 1] - anchors[index];
    const double exact = static_cast<double>(remaining_count) * interval_length / total_length;
    allocation[index] = static_cast<std::size_t>(std::floor(exact));
    allocated += allocation[index];
    fractional_parts.emplace_back(exact - std::floor(exact), index);
  }

  std::sort(
    fractional_parts.begin(), fractional_parts.end(),
    [](const auto & lhs, const auto & rhs) {
      return lhs.first > rhs.first;
    });
  for (std::size_t index = allocated; index < remaining_count; ++index) {
    ++allocation[fractional_parts[index - allocated].second];
  }

  std::vector<double> sample_distances;
  sample_distances.reserve(point_count);
  sample_distances.push_back(anchors.front());
  for (std::size_t interval = 0; interval < interval_count; ++interval) {
    const double from = anchors[interval];
    const double to = anchors[interval + 1];
    const std::size_t inserted_count = allocation[interval];
    for (std::size_t index = 1; index <= inserted_count; ++index) {
      const double ratio = static_cast<double>(index) /
        static_cast<double>(inserted_count + 1);
      sample_distances.push_back(from + ratio * (to - from));
    }
    sample_distances.push_back(to);
  }
  return sample_distances;
}

geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.z = std::sin(yaw * 0.5);
  quaternion.w = std::cos(yaw * 0.5);
  return quaternion;
}

bool isValidQuaternion(const geometry_msgs::msg::Quaternion & quaternion)
{
  const double squared_norm =
    quaternion.x * quaternion.x + quaternion.y * quaternion.y +
    quaternion.z * quaternion.z + quaternion.w * quaternion.w;
  return squared_norm > kEpsilon;
}

void assignOrientations(nav_msgs::msg::Path & path, const nav_msgs::msg::Path & input)
{
  if (path.poses.empty()) {
    return;
  }

  double last_yaw = 0.0;
  for (std::size_t index = 0; index + 1 < path.poses.size(); ++index) {
    std::size_t next_index = index + 1;
    while (
      next_index < path.poses.size() &&
      planarDistance(
        path.poses[index].pose.position,
        path.poses[next_index].pose.position) <= kEpsilon)
    {
      ++next_index;
    }
    if (next_index < path.poses.size()) {
      const auto & current = path.poses[index].pose.position;
      const auto & next = path.poses[next_index].pose.position;
      last_yaw = std::atan2(next.y - current.y, next.x - current.x);
    }
    path.poses[index].pose.orientation = quaternionFromYaw(last_yaw);
  }

  if (!input.poses.empty() && isValidQuaternion(input.poses.back().pose.orientation)) {
    path.poses.back().pose.orientation = input.poses.back().pose.orientation;
  } else {
    path.poses.back().pose.orientation = quaternionFromYaw(last_yaw);
  }
}

}  // namespace

nav_msgs::msg::Path samplePath(
  const nav_msgs::msg::Path & input,
  const PathSamplingOptions & options)
{
  if (options.point_count < 2) {
    throw std::invalid_argument("point_count must be at least 2");
  }

  nav_msgs::msg::Path output;
  output.header = input.header;
  if (input.poses.empty()) {
    return output;
  }

  const auto cumulative = cumulativeDistances(input);
  const double total_length = cumulative.back();
  output.poses.reserve(options.point_count);

  if (total_length <= kEpsilon) {
    auto repeated_pose = input.poses.back();
    repeated_pose.header = output.header;
    if (!isValidQuaternion(repeated_pose.pose.orientation)) {
      repeated_pose.pose.orientation.w = 1.0;
    }
    output.poses.assign(options.point_count, repeated_pose);
    return output;
  }

  const auto corner_distances = detectCornerDistances(input, cumulative, options);
  const auto sample_distances = allocateSampleDistances(
    total_length, corner_distances, options.point_count);

  for (const double distance : sample_distances) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = output.header;
    pose.pose.position = interpolatePoint(input, cumulative, distance);
    output.poses.push_back(std::move(pose));
  }
  assignOrientations(output, input);
  return output;
}

bool pathsDiffer(
  const nav_msgs::msg::Path & lhs,
  const nav_msgs::msg::Path & rhs,
  double position_threshold)
{
  if (position_threshold < 0.0) {
    throw std::invalid_argument("position_threshold must not be negative");
  }
  if (lhs.header.frame_id != rhs.header.frame_id || lhs.poses.size() != rhs.poses.size()) {
    return true;
  }
  for (std::size_t index = 0; index < lhs.poses.size(); ++index) {
    if (planarDistance(lhs.poses[index].pose.position, rhs.poses[index].pose.position) >
      position_threshold)
    {
      return true;
    }
  }
  return false;
}

}  // namespace rm_navigation
