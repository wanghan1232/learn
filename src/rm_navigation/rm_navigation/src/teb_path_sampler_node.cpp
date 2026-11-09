// Sample the first metre of each TEB local plan and transform it into base_link
// for a downstream path follower. This node does not perform serial transmission
// or collision checking.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace rm_navigation
{
namespace
{
constexpr double kEpsilon = 1e-9;
constexpr double kPi = 3.14159265358979323846;

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  // Normalise first, allowing small numerical errors in incoming quaternions.
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  const double x = q.x / norm;
  const double y = q.y / norm;
  const double z = q.z / norm;
  const double w = q.w / norm;
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

geometry_msgs::msg::PoseStamped interpolate(
  const geometry_msgs::msg::PoseStamped & from,
  const geometry_msgs::msg::PoseStamped & to, double ratio,
  const std_msgs::msg::Header & header)
{
  geometry_msgs::msg::PoseStamped result;
  result.header = header;
  result.pose.position.x = from.pose.position.x +
    ratio * (to.pose.position.x - from.pose.position.x);
  result.pose.position.y = from.pose.position.y +
    ratio * (to.pose.position.y - from.pose.position.y);
  // TEB can encode visualisation time in z; it is not terrain height.
  result.pose.position.z = 0.0;
  const double from_yaw = yawOf(from.pose.orientation);
  const double delta = std::remainder(yawOf(to.pose.orientation) - from_yaw, 2.0 * kPi);
  const double yaw = from_yaw + ratio * delta;
  result.pose.orientation.z = std::sin(yaw * 0.5);
  result.pose.orientation.w = std::cos(yaw * 0.5);
  return result;
}
}  // namespace

class TebPathSamplerNode : public rclcpp::Node
{
public:
  TebPathSamplerNode()
  : Node("teb_path_sampler"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    const auto input = declare_parameter<std::string>("input_topic", "/local_plan");
    const auto output = declare_parameter<std::string>("output_topic", "/local_plan_sampled");
    const auto goal_topic = declare_parameter<std::string>("goal_topic", "/goal_pose");
    lookahead_distance_ = declare_parameter<double>("lookahead_distance", 1.0);
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
    const auto max_points = declare_parameter<int64_t>("max_points", 5);
    if (!std::isfinite(lookahead_distance_) || lookahead_distance_ <= 0.0 ||
      max_points < 2 || max_points > 1000 || input == output || target_frame_.empty() ||
      goal_topic.empty())
    {
      throw std::invalid_argument(
      "Require a positive finite lookahead_distance, 2..1000 max_points, "
              "a target frame, and different input/output topics");
    }
    max_points_ = static_cast<std::size_t>(max_points);
    // Volatile durability avoids handing a cached, obsolete path to a new consumer.
    publisher_ = create_publisher<nav_msgs::msg::Path>(output, rclcpp::QoS(1));
    subscription_ = create_subscription<nav_msgs::msg::Path>(
      input, rclcpp::QoS(1),
      std::bind(&TebPathSamplerNode::pathCallback, this, std::placeholders::_1));
    goal_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic, rclcpp::QoS(1),
      std::bind(&TebPathSamplerNode::goalCallback, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(), "%s -> %s: up to %zu points over %.3f m, transformed to %s",
      input.c_str(), output.c_str(), max_points_, lookahead_distance_, target_frame_.c_str());
  }

private:
  void pathCallback(const nav_msgs::msg::Path::SharedPtr input)
  {
    nav_msgs::msg::Path output;
    output.header = input->header;
    if (input->poses.empty()) {
      transformAndPublish(output);
      return;
    }

    std::vector<double> distances(input->poses.size(), 0.0);
    bool valid = !input->header.frame_id.empty();
    for (std::size_t i = 0; i < input->poses.size(); ++i) {
      const auto & pose = input->poses[i];
      const auto & p = pose.pose.position;
      const auto & q = pose.pose.orientation;
      const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
      valid = valid && std::isfinite(p.x) && std::isfinite(p.y) &&
        std::isfinite(norm) && norm > kEpsilon &&
        (pose.header.frame_id.empty() || pose.header.frame_id == input->header.frame_id);
      if (i > 0) {
        const auto & previous = input->poses[i - 1].pose.position;
        distances[i] = distances[i - 1] + std::hypot(p.x - previous.x, p.y - previous.y);
        valid = valid && std::isfinite(distances[i]);
      }
    }
    if (!valid) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Rejected path: invalid x/y/orientation or missing/inconsistent frame; publishing empty path");
      transformAndPublish(output);
      return;
    }

    double goal_yaw = 0.0;
    if (!goalYawInFrame(input->header.frame_id, goal_yaw)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "No valid RViz goal pose available in frame '%s'; publishing empty sampled path",
        input->header.frame_id.c_str());
      transformAndPublish(output);
      return;
    }

    const auto & first = input->poses.front();
    const auto & last = input->poses.back();
    const double length = std::min(lookahead_distance_, distances.back());
    if (length <= kEpsilon) {
      output.poses.push_back(interpolate(first, first, 0.0, output.header));
      // Retain an in-place turn's final heading even though its arc length is zero.
      if (std::abs(std::remainder(
          yawOf(last.pose.orientation) - yawOf(first.pose.orientation), 2.0 * kPi)) >
        kEpsilon)
      {
        output.poses.push_back(interpolate(last, last, 0.0, output.header));
      }
      applyGoalYaw(output, goal_yaw);
      transformAndPublish(output);
      return;
    }

    // Full window: five points at 0, .25, .5, .75, 1 m by default.
    // Short paths use fewer, evenly spaced points and include their endpoint.
    const double spacing = lookahead_distance_ / static_cast<double>(max_points_ - 1);
    const auto intervals = static_cast<std::size_t>(
      std::ceil(std::clamp(length / spacing, 1.0, static_cast<double>(max_points_ - 1))));
    for (std::size_t i = 0; i <= intervals; ++i) {
      const double distance = length * static_cast<double>(i) / static_cast<double>(intervals);
      if (i == 0) {
        output.poses.push_back(interpolate(first, first, 0.0, output.header));
      } else if (distance >= distances.back()) {
        output.poses.push_back(interpolate(last, last, 0.0, output.header));
      } else {
        const auto upper = std::upper_bound(distances.begin(), distances.end(), distance);
        const auto next = static_cast<std::size_t>(upper - distances.begin());
        const double ratio = (distance - distances[next - 1]) /
          (distances[next] - distances[next - 1]);
        output.poses.push_back(interpolate(
          input->poses[next - 1], input->poses[next], ratio, output.header));
      }
    }
    // Publish on every input update, even when the geometry has not changed.
    applyGoalYaw(output, goal_yaw);
    transformAndPublish(output);
  }

  void applyGoalYaw(nav_msgs::msg::Path & path, double yaw)
  {
    for (auto & pose : path.poses) {
      pose.pose.orientation.x = 0.0;
      pose.pose.orientation.y = 0.0;
      pose.pose.orientation.z = std::sin(yaw * 0.5);
      pose.pose.orientation.w = std::cos(yaw * 0.5);
    }
  }

  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr goal)
  {
    const auto & q = goal->pose.orientation;
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (goal->header.frame_id.empty() || !std::isfinite(norm) || norm <= kEpsilon) {
      RCLCPP_WARN(get_logger(), "Ignoring RViz goal with invalid frame or orientation");
      return;
    }
    latest_goal_ = *goal;
  }

  bool goalYawInFrame(const std::string & frame, double & yaw)
  {
    if (!latest_goal_) {
      return false;
    }
    try {
      auto goal = *latest_goal_;
      if (goal.header.frame_id != frame) {
        const auto transform = tf_buffer_.lookupTransform(
          frame, goal.header.frame_id, tf2::TimePointZero);
        geometry_msgs::msg::PoseStamped transformed_goal;
        tf2::doTransform(goal, transformed_goal, transform);
        goal = std::move(transformed_goal);
      }
      yaw = yawOf(goal.pose.orientation);
      return std::isfinite(yaw);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Could not transform RViz goal from '%s' to '%s': %s",
        latest_goal_->header.frame_id.c_str(), frame.c_str(), ex.what());
      return false;
    }
  }

  void transformAndPublish(nav_msgs::msg::Path & path)
  {
    try {
      if (!path.poses.empty() && path.header.frame_id != target_frame_) {
        // A local plan can be stamped slightly ahead of the newest localization TF.
        // Use one latest transform for the whole path so all points share the same
        // robot pose and a small timestamp skew cannot turn a valid path into empty.
        const auto transform = tf_buffer_.lookupTransform(
          target_frame_, path.header.frame_id, tf2::TimePointZero);
        for (auto & pose : path.poses) {
          if (pose.header.frame_id.empty()) {
            pose.header = path.header;
          }
          geometry_msgs::msg::PoseStamped transformed_pose;
          tf2::doTransform(pose, transformed_pose, transform);
          transformed_pose.header.frame_id = target_frame_;
          transformed_pose.header.stamp = transform.header.stamp;
          pose = std::move(transformed_pose);
        }
        path.header.stamp = transform.header.stamp;
      } else {
        for (auto & pose : path.poses) {
          pose.header.frame_id = target_frame_;
        }
      }
      path.header.frame_id = target_frame_;
      publisher_->publish(path);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Could not transform sampled path from '%s' to '%s': %s; publishing empty path",
        path.header.frame_id.c_str(), target_frame_.c_str(), ex.what());
      nav_msgs::msg::Path empty_path;
      empty_path.header = path.header;
      empty_path.header.frame_id = target_frame_;
      publisher_->publish(empty_path);
    }
  }

  double lookahead_distance_{1.0};
  std::size_t max_points_{5};
  std::string target_frame_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
  std::optional<geometry_msgs::msg::PoseStamped> latest_goal_;
};
}  // namespace rm_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rm_navigation::TebPathSamplerNode>());
  rclcpp::shutdown();
  return 0;
}
