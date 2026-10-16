#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_navigation/path_sampler.hpp"

namespace rm_navigation
{

class FixedPathSamplerNode : public rclcpp::Node
{
public:
  FixedPathSamplerNode()
  : Node("fixed_path_sampler")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/plan");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/plan_fixed");
    required_frame_id_ = declare_parameter<std::string>("required_frame_id", "map");

    const auto point_count = declare_parameter<int64_t>("point_count", 20);
    const auto corner_angle_threshold_deg =
      declare_parameter<double>("corner_angle_threshold_deg", 20.0);
    options_.corner_window_distance =
      declare_parameter<double>("corner_window_distance", 0.2);
    options_.corner_min_separation =
      declare_parameter<double>("corner_min_separation", 0.15);
    path_change_threshold_ = declare_parameter<double>("path_change_threshold", 0.1);

    if (point_count < 2) {
      throw std::invalid_argument("point_count must be at least 2");
    }
    if (
      corner_angle_threshold_deg < 0.0 || corner_angle_threshold_deg > 180.0 ||
      options_.corner_window_distance <= 0.0 || options_.corner_min_separation <= 0.0 ||
      path_change_threshold_ < 0.0)
    {
      throw std::invalid_argument("invalid path sampler parameter value");
    }

    options_.point_count = static_cast<std::size_t>(point_count);
    constexpr double kPi = 3.14159265358979323846;
    options_.corner_angle_threshold_rad = corner_angle_threshold_deg * kPi / 180.0;

    const auto output_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    publisher_ = create_publisher<nav_msgs::msg::Path>(output_topic, output_qos);
    subscription_ = create_subscription<nav_msgs::msg::Path>(
      input_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      std::bind(&FixedPathSamplerNode::pathCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Sampling %s into %zu map-frame points on %s",
      input_topic.c_str(), options_.point_count, output_topic.c_str());
  }

private:
  void publishIfChanged(nav_msgs::msg::Path path)
  {
    if (!has_last_path_ || pathsDiffer(last_path_, path, path_change_threshold_)) {
      publisher_->publish(path);
      last_path_ = std::move(path);
      has_last_path_ = true;
    }
  }

  void pathCallback(const nav_msgs::msg::Path::SharedPtr message)
  {
    if (!message) {
      return;
    }

    if (!message->poses.empty() && message->header.frame_id != required_frame_id_) {
      RCLCPP_ERROR(
        get_logger(),
        "Rejected path in frame '%s'; required frame is '%s'",
        message->header.frame_id.c_str(), required_frame_id_.c_str());
      nav_msgs::msg::Path invalid_path;
      invalid_path.header = message->header;
      invalid_path.header.frame_id = required_frame_id_;
      publishIfChanged(std::move(invalid_path));
      return;
    }

    auto sampled_path = samplePath(*message, options_);
    if (sampled_path.poses.empty()) {
      sampled_path.header.frame_id = required_frame_id_;
      RCLCPP_WARN(get_logger(), "Received an empty global path; clearing /plan_fixed");
    } else {
      RCLCPP_INFO(
        get_logger(), "Prepared %zu points from %zu input path poses",
        sampled_path.poses.size(), message->poses.size());
    }
    publishIfChanged(std::move(sampled_path));
  }

  PathSamplingOptions options_;
  double path_change_threshold_{0.1};
  std::string required_frame_id_{"map"};
  bool has_last_path_{false};
  nav_msgs::msg::Path last_path_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subscription_;
};

}  // namespace rm_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rm_navigation::FixedPathSamplerNode>());
  rclcpp::shutdown();
  return 0;
}
