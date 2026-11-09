#include <memory>
#include <functional>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

class OdomAxisMapper final : public rclcpp::Node
{
public:
  OdomAxisMapper()
  : Node("odom_axis_mapper")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/lio/imu/odom");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/Odometry");
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    publisher_ = create_publisher<nav_msgs::msg::Odometry>(output_topic, 10);
    subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      input_topic, 10,
      std::bind(&OdomAxisMapper::on_odometry, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "里程计坐标轴转换：%s -> %s；IMU +x后/+y右 转为 base_link +x前/+y左",
      input_topic.c_str(), output_topic.c_str());
  }

private:
  void on_odometry(const nav_msgs::msg::Odometry::SharedPtr input)
  {
    auto output = *input;
    output.header.frame_id = input->header.frame_id.empty() ? "odom" : input->header.frame_id;
    output.child_frame_id = "base_link";

    // IMU 的 +x 朝后、+y 朝右；base_link 的 +x 朝前、+y 朝左。
    // 两坐标轴原点按当前安装描述视为重合，因此 odom 中的位置不变。
    // 姿态右乘 IMU 到 base_link 的固定 180 度 yaw 旋转。
    tf2::Quaternion odom_from_imu;
    tf2::fromMsg(input->pose.pose.orientation, odom_from_imu);
    tf2::Quaternion imu_from_base;
    imu_from_base.setRPY(0.0, 0.0, 3.1415926535897932);
    tf2::Quaternion odom_from_base = odom_from_imu * imu_from_base;
    odom_from_base.normalize();
    output.pose.pose.orientation = tf2::toMsg(odom_from_base);

    // twist 按 Odometry 约定在 child_frame_id 中表达，只做坐标分量换基：
    // base_x=-imu_x，base_y=-imu_y；这不是对速度估计值另做补偿。
    output.twist.twist.linear.x = -input->twist.twist.linear.x;
    output.twist.twist.linear.y = -input->twist.twist.linear.y;
    output.twist.twist.linear.z = input->twist.twist.linear.z;
    output.twist.twist.angular.x = -input->twist.twist.angular.x;
    output.twist.twist.angular.y = -input->twist.twist.angular.y;
    output.twist.twist.angular.z = input->twist.twist.angular.z;

    publisher_->publish(output);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = output.header;
    transform.child_frame_id = output.child_frame_id;
    transform.transform.translation.x = output.pose.pose.position.x;
    transform.transform.translation.y = output.pose.pose.position.y;
    transform.transform.translation.z = output.pose.pose.position.z;
    transform.transform.rotation = output.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomAxisMapper>());
  rclcpp::shutdown();
  return 0;
}
