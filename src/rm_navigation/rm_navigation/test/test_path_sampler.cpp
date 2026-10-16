#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "nav_msgs/msg/path.hpp"
#include "rm_navigation/path_sampler.hpp"

namespace
{

nav_msgs::msg::Path makePath(const std::vector<std::pair<double, double>> & points)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (const auto & [x, y] : points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  return path;
}

TEST(PathSampler, SamplesStraightPathWithFixedCount)
{
  std::vector<std::pair<double, double>> points;
  for (int index = 0; index <= 100; ++index) {
    points.emplace_back(static_cast<double>(index) * 0.1, 0.0);
  }

  rm_navigation::PathSamplingOptions options;
  options.point_count = 20;
  const auto sampled = rm_navigation::samplePath(makePath(points), options);

  ASSERT_EQ(sampled.poses.size(), 20U);
  EXPECT_EQ(sampled.header.frame_id, "map");
  EXPECT_NEAR(sampled.poses.front().pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(sampled.poses.back().pose.position.x, 10.0, 1e-9);
  for (std::size_t index = 1; index < sampled.poses.size(); ++index) {
    EXPECT_GT(
      sampled.poses[index].pose.position.x,
      sampled.poses[index - 1].pose.position.x);
  }
}

TEST(PathSampler, PreservesSharpCorner)
{
  const auto input = makePath(
    {
      {0.0, 0.0}, {0.4, 0.0}, {0.8, 0.0}, {1.0, 0.0},
      {1.0, 0.4}, {1.0, 0.8}, {1.0, 1.0}});
  rm_navigation::PathSamplingOptions options;
  options.point_count = 6;
  options.corner_angle_threshold_rad = 0.3;
  options.corner_window_distance = 0.2;

  const auto sampled = rm_navigation::samplePath(input, options);

  ASSERT_EQ(sampled.poses.size(), 6U);
  const bool contains_corner = std::any_of(
    sampled.poses.begin(), sampled.poses.end(),
    [](const auto & pose) {
      return std::abs(pose.pose.position.x - 1.0) < 1e-9 &&
      std::abs(pose.pose.position.y) < 1e-9;
    });
  EXPECT_TRUE(contains_corner);
}

TEST(PathSampler, InterpolatesShortPathToRequestedCount)
{
  rm_navigation::PathSamplingOptions options;
  options.point_count = 20;
  const auto sampled = rm_navigation::samplePath(
    makePath({{2.0, -1.0}, {3.0, -1.0}}), options);

  ASSERT_EQ(sampled.poses.size(), 20U);
  EXPECT_NEAR(sampled.poses.front().pose.position.x, 2.0, 1e-9);
  EXPECT_NEAR(sampled.poses.back().pose.position.x, 3.0, 1e-9);
}

TEST(PathSampler, RepeatsZeroLengthGoal)
{
  rm_navigation::PathSamplingOptions options;
  options.point_count = 20;
  const auto sampled = rm_navigation::samplePath(makePath({{4.0, 5.0}}), options);

  ASSERT_EQ(sampled.poses.size(), 20U);
  for (const auto & pose : sampled.poses) {
    EXPECT_DOUBLE_EQ(pose.pose.position.x, 4.0);
    EXPECT_DOUBLE_EQ(pose.pose.position.y, 5.0);
  }
}

TEST(PathSampler, LeavesEmptyPathEmpty)
{
  rm_navigation::PathSamplingOptions options;
  options.point_count = 20;
  const auto sampled = rm_navigation::samplePath(makePath({}), options);
  EXPECT_TRUE(sampled.poses.empty());
}

TEST(PathSampler, DetectsMeaningfulPathChanges)
{
  const auto original = makePath({{0.0, 0.0}, {1.0, 0.0}});
  const auto small_change = makePath({{0.0, 0.0}, {1.05, 0.0}});
  const auto large_change = makePath({{0.0, 0.0}, {1.2, 0.0}});

  EXPECT_FALSE(rm_navigation::pathsDiffer(original, small_change, 0.1));
  EXPECT_TRUE(rm_navigation::pathsDiffer(original, large_change, 0.1));
}

}  // namespace
