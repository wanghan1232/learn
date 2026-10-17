#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

class RobotBodyCloudFilter final : public rclcpp::Node
{
public:
  RobotBodyCloudFilter()
  : Node("robot_body_cloud_filter")
  {
    const auto input_topic = declare_parameter<std::string>(
      "input_topic", "/livox/lidar/pointcloud");
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/livox/lidar/pointcloud_filtered");

    min_x_ = declare_parameter<double>("min_x_imu", -0.25);
    max_x_ = declare_parameter<double>("max_x_imu", 0.25);
    min_y_ = declare_parameter<double>("min_y_imu", -0.35);
    max_y_ = declare_parameter<double>("max_y_imu", 0.15);
    min_z_ = declare_parameter<double>("min_z", -0.32);
    max_z_ = declare_parameter<double>("max_z", 0.26);
    rear_corner_start_y_ = declare_parameter<double>("rear_corner_start_y_imu", -0.25);
    rear_corner_min_x_ = declare_parameter<double>("rear_corner_min_x_imu", -0.30);
    rear_corner_max_x_ = declare_parameter<double>("rear_corner_max_x_imu", 0.30);
    rear_corner_min_y_ = declare_parameter<double>("rear_corner_min_y_imu", -0.43);
    right_rear_min_x_ = declare_parameter<double>("right_rear_min_x_imu", 0.25);
    right_rear_max_x_ = declare_parameter<double>("right_rear_max_x_imu", 0.33);
    right_rear_min_y_ = declare_parameter<double>("right_rear_min_y_imu", -0.46);
    right_rear_max_y_ = declare_parameter<double>("right_rear_max_y_imu", -0.25);

    lidar_to_imu_x_sign_ = declare_parameter<double>("lidar_to_imu_x_sign", -1.0);
    lidar_to_imu_y_sign_ = declare_parameter<double>("lidar_to_imu_y_sign", -1.0);
    lidar_to_imu_z_sign_ = declare_parameter<double>("lidar_to_imu_z_sign", 1.0);

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, 10);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic, 10,
      std::bind(&RobotBodyCloudFilter::filter_cloud, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "车身点云过滤已启动：输入 %s，输出 %s；IMU轴向包围范围 x[%.2f, %.2f] y[%.2f, %.2f] z[%.2f, %.2f] 米",
      input_topic.c_str(), output_topic.c_str(),
      min_x_, max_x_, min_y_, max_y_, min_z_, max_z_);
  }

private:
  static const sensor_msgs::msg::PointField * find_field(
    const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
  {
    for (const auto & field : cloud.fields) {
      if (field.name == name) {
        return &field;
      }
    }
    return nullptr;
  }

  static bool read_coordinate(
    const uint8_t * point, const sensor_msgs::msg::PointField & field,
    bool big_endian, double & value)
  {
    if (field.datatype == sensor_msgs::msg::PointField::FLOAT32) {
      uint32_t bits = 0;
      if (big_endian) {
        bits = (static_cast<uint32_t>(point[field.offset]) << 24) |
          (static_cast<uint32_t>(point[field.offset + 1]) << 16) |
          (static_cast<uint32_t>(point[field.offset + 2]) << 8) |
          static_cast<uint32_t>(point[field.offset + 3]);
      } else {
        bits = static_cast<uint32_t>(point[field.offset]) |
          (static_cast<uint32_t>(point[field.offset + 1]) << 8) |
          (static_cast<uint32_t>(point[field.offset + 2]) << 16) |
          (static_cast<uint32_t>(point[field.offset + 3]) << 24);
      }
      float decoded = 0.0F;
      std::memcpy(&decoded, &bits, sizeof(decoded));
      value = decoded;
      return true;
    }

    if (field.datatype == sensor_msgs::msg::PointField::FLOAT64) {
      uint64_t bits = 0;
      for (size_t index = 0; index < sizeof(bits); ++index) {
        const size_t shift_index = big_endian ? sizeof(bits) - 1 - index : index;
        bits |= static_cast<uint64_t>(point[field.offset + index]) << (8 * shift_index);
      }
      double decoded = 0.0;
      std::memcpy(&decoded, &bits, sizeof(decoded));
      value = decoded;
      return true;
    }

    return false;
  }

  void filter_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr input)
  {
    const auto * x_field = find_field(*input, "x");
    const auto * y_field = find_field(*input, "y");
    const auto * z_field = find_field(*input, "z");
    if (x_field == nullptr || y_field == nullptr || z_field == nullptr ||
      input->point_step == 0)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "输入点云缺少有效的 x/y/z 字段，无法过滤车身点");
      return;
    }

    auto output = *input;
    output.height = 1;
    output.width = 0;
    output.row_step = 0;
    output.data.clear();
    output.data.reserve(input->data.size());

    const size_t point_count = static_cast<size_t>(input->width) * input->height;
    size_t kept_count = 0;
    for (size_t index = 0; index < point_count; ++index) {
      const size_t row = index / input->width;
      const size_t column = index % input->width;
      const size_t byte_offset = row * input->row_step + column * input->point_step;
      if (byte_offset + input->point_step > input->data.size()) {
        break;
      }

      const auto * point = input->data.data() + byte_offset;
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      if (!read_coordinate(point, *x_field, input->is_bigendian, x) ||
        !read_coordinate(point, *y_field, input->is_bigendian, y) ||
        !read_coordinate(point, *z_field, input->is_bigendian, z))
      {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "点云 x/y/z 字段必须是 FLOAT32 或 FLOAT64");
        return;
      }

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }

      // MID360 外参的旋转部分为绕 z 轴旋转 180 度；只旋转点坐标，
      // 以雷达原点为中心的实测车身边界不需要再加外参平移。
      const double x_imu = lidar_to_imu_x_sign_ * x;
      const double y_imu = lidar_to_imu_y_sign_ * y;
      const double z_imu = lidar_to_imu_z_sign_ * z;
      const bool inside_main_body =
        x_imu >= min_x_ && x_imu <= max_x_ &&
        y_imu >= min_y_ && y_imu <= max_y_ &&
        z_imu >= min_z_ && z_imu <= max_z_;
      // 仅在车尾区域增加少量横向和纵向裕量，覆盖车身左右后角回波。
      const bool inside_rear_corners =
        y_imu >= rear_corner_min_y_ && y_imu <= rear_corner_start_y_ &&
        x_imu >= rear_corner_min_x_ && x_imu <= rear_corner_max_x_ &&
        z_imu >= min_z_ && z_imu <= max_z_;
      // IMU 的 x 正方向是机器人右侧，只在右后角再增加少量过滤范围。
      const bool inside_right_rear_extension =
        x_imu >= right_rear_min_x_ && x_imu <= right_rear_max_x_ &&
        y_imu >= right_rear_min_y_ && y_imu <= right_rear_max_y_ &&
        z_imu >= min_z_ && z_imu <= max_z_;

      if (!inside_main_body && !inside_rear_corners && !inside_right_rear_extension) {
        output.data.insert(
          output.data.end(), point, point + input->point_step);
        ++kept_count;
      }
    }

    output.width = static_cast<uint32_t>(kept_count);
    output.row_step = output.width * output.point_step;
    publisher_->publish(output);
  }

  double min_x_ = -0.25;
  double max_x_ = 0.25;
  double min_y_ = -0.35;
  double max_y_ = 0.15;
  double min_z_ = -0.32;
  double max_z_ = 0.26;
  double rear_corner_start_y_ = -0.25;
  double rear_corner_min_x_ = -0.30;
  double rear_corner_max_x_ = 0.30;
  double rear_corner_min_y_ = -0.43;
  double right_rear_min_x_ = 0.25;
  double right_rear_max_x_ = 0.33;
  double right_rear_min_y_ = -0.46;
  double right_rear_max_y_ = -0.25;
  double lidar_to_imu_x_sign_ = -1.0;
  double lidar_to_imu_y_sign_ = -1.0;
  double lidar_to_imu_z_sign_ = 1.0;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotBodyCloudFilter>());
  rclcpp::shutdown();
  return 0;
}
