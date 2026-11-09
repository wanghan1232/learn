# 项目进度与交接说明

> 更新日期：2026-11-09
> 用途：新对话开始时先读本文，再检查工作区实际状态；本文记录当前已知情况，不代表所有功能已在实物上验证。

## 项目概况

这是一个基于 ROS 2 Humble 的移动机器人导航/建图工作区。实物启动入口是 `rm_nav_bringup/bringup_real.launch.py`，导航使用 Nav2；工作区包含 FAST-LIO、Point-LIO、Super-LIO，以及 TEB 路径采样节点。

## 当前确认的运行结构

- 实物启动入口支持 `mode:=nav` 或 `mode:=mapping`，地图/场地由 `world:=<地图名>` 选择，LIO 由 `lio:=fastlio|pointlio|super_lio` 选择。
- 实物启动的 Super-LIO 分支同时启动 `hipnuc_imu` 的 `IMU_publisher` 和 `super_lio_node`。
- 当前 Super-LIO 分支由独立节点 `odom_axis_mapper` 订阅 `/lio/imu/odom` 并发布 `/Odometry`。按最新确认，IMU `+x=车后、+y=车右`；节点将其转换为 ROS `base_link +x=车前、+y=车左`，姿态右乘 180° yaw，速度 x/y 分量取反，并广播对应 TF；这不是简单的话题重命名。
- Super-LIO 自己的 `/tf` 在该分支重映射至 `/lio/tf`，避免未转换 TF 与转换 TF 重复。运行时仍需检查 `/lio/imu/odom` 的实际 `header.frame_id`；若它是 `world` 而不是 `odom`，会与 AMCL 的 `map -> odom` 树断开。
- Nav2 启动文件会启动 `teb_path_sampler`。当前配置将局部路径转换到 `base_link` 后发布 `/local_plan_sampled`；运行时可查看 `header.frame_id` 确认。导航未启动或没有局部路径时，该话题可能没有可用点。
- 当前实车和仿真 Nav2 参数均使用 DWB 控制器（`dwb_core::DWBLocalPlanner`）；全局规划器仍为 NavFn（`nav2_navfn_planner/NavfnPlanner`）。控制器原始速度输出重映射为 `/cmd_vel_nav`，Nav2 velocity smoother 将平滑后的指令发布到 `/cmd_vel`。实车默认不启用 `fake_vel_transform`。
- 实车 local/global costmap 的 `robot_radius` 当前均为 0.43 米（430 mm）；膨胀层半径分别为局部 0.6 米、全局 0.7 米。
- `fixed_path_sampler` 是另一套节点，不应与 `teb_path_sampler` 混为一谈。需要以实际运行节点/话题检查为准。
- 实物启动会运行独立的 `robot_body_cloud_filter`：原始 `/livox/lidar/pointcloud` 过滤后发布 `/livox/lidar/pointcloud_filtered`，实物地面分割节点订阅过滤后的话题。Super-LIO 仍订阅驱动原始雷达话题，过滤器只影响建图/导航障碍物感知链。

## 地图坐标

`src/rm_nav_bringup/map/site02.yaml` 元数据：

```yaml
image: site02.pgm
mode: trinary
resolution: 0.05
origin: [-13.2, -12.4, 0]
```

因此 site02 是 ROS `map` 坐标系下的二维占据栅格地图，分辨率为 0.05 米/格，地图原点位姿为 x=-13.2 米、y=-12.4 米、偏航角 0。地图坐标轴与 ROS 平面坐标约定对齐：x 向右、y 向上。此原点是地图栅格原点，不是机器人初始位姿。site03 当前元数据与 site02 相同；启动时仍需确认相应 `.pgm` 文件存在。site08 地图已纳入仓库跟踪，元数据见 `src/rm_nav_bringup/map/site08.yaml`（分辨率 0.05 米/格，原点 `[-15.1, -14.2, 0]`）。

## Super-LIO 与坐标问题（未完成实物验证）

用户最新确认：IMU 的 +x 是机器人正后方、+y 是机器人正右方；ROS/Nav2 常规 `base_link` 则是 +x 前方、+y 左方。此前直接将 `/lio/imu/odom` 重映射成 `/Odometry` 并标记为 `base_link` 不正确。现通过独立节点将 IMU 轴转换成 `base_link` 轴，不修改 Super-LIO 源码。

重要区别：

- `odom_axis_mapper` 假设 IMU 与底盘中心位置重合；它不变换 `odom` 下的位置，只把姿态右乘固定 180° yaw，并将 twist 分量从 IMU 轴换到 `base_link` 轴（`base_x=-imu_x`、`base_y=-imu_y`）。这属于坐标表达转换，不是额外的速度补偿。
- 这一实现已完成构建，但尚未在实物上验证。需确认 URDF 的 `base_link` 轴定义、IMU 与底盘原点偏移、Super-LIO 实际 TF 输出与 AMCL 的 `map -> odom` 链。
- 启动后应检查 `/Odometry`、`/lio/tf`、`/tf`、`/tf_static` 与 frame_id，并分别低速测试机器人纯前进和纯侧移，确认里程计变化及 RViz 方向一致。

## 实物车身点云过滤

用户最新实测 MID360 周边车身边界（以雷达为原点、IMU 轴向表示）：离地 0.2544 米、前方 0.31702 米、后方 0.47002 米、上方 0.3778 米、左方 0.35451 米、右方 0.25149 米。过滤框按这些边界设置，未额外增加裕量。地面分割的 `sensor_height` 使用雷达到地面的 0.2544 米；该值描述输入点云传感器原点高度，不是 IMU 高度。

Super-LIO MID360 外参当前设置为平移 `[-0.04168, 0.05325, 0.1667] m`、旋转单位阵，因此 `robot_body_cloud_filter` 不对原始 Livox 点云的 x、y 取反。过滤器输入为 `/livox/lidar/pointcloud`，输出为 `/livox/lidar/pointcloud_filtered`；实物地面分割和 `/scan` 障碍物链使用过滤后点云，Super-LIO 自身输入未改。

当前按最新实测尺寸设置的车身过滤框（以雷达为原点，启动文件会覆盖节点默认值）为：

```text
单一包围框：x[-0.51526, 0.47002]，y[-0.35451, 0.3604]，z[-0.2544, 0.52513] 米
```

其中 `+x` 是机器人后方、`+y` 是机器人右侧、`+z` 向上。当前前方、右方和上方范围已按后续实测调整，以启动文件中的上述最终值为准。Nav2 local/global costmap 的 `robot_radius` 当前均为 0.43 米。IMU 位于车体中心，符合里程计节点的位置原点假设。需在 RViz 对比原始点云、过滤后点云和 `/segmentation/obstacle`，确认车身点被滤除且近距离障碍保留。
- 实物运动测试需确保急停可用、周边留有空间；每次只验证一个方向。

## 实物已有地图启动命令

以下是历史上使用过的启动形式。启动前先确认工作区已构建、环境已 source、雷达/IMU 与底盘处于可运行状态，并停止重复的导航实例：

```bash
cd /home/mei/pb_rmsimulation
source /opt/ros/humble/setup.bash
source install/setup.bash

ROS_LOG_DIR=/tmp/rm_nav_real_ros_logs ros2 launch rm_nav_bringup bringup_real.launch.py \
  mode:=nav localization:=amcl world:=site06 lio:=super_lio \
  nav_rviz:=True lio_rviz:=False
```

启动后在 RViz 使用 “2D Pose Estimate” 设置 AMCL 初始位姿。若地图可见但 `map -> base_link` 不存在，检查 `/map_server`、`/amcl` 和 `/lifecycle_manager_navigation` 的生命周期状态，以及 `/lio/imu/odom` 的 frame_id。

常用检查命令：

```bash
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo map base_link
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /lifecycle_manager_navigation
```

建图模式不发布静态 `map`，因此不能用建图模式判断已有地图导航的 `map -> odom` 是否正常。

## 实物重新建图

使用 Super-LIO 重新建图的启动命令：

```bash
cd /home/mei/pb_rmsimulation
source /opt/ros/humble/setup.bash
source install/setup.bash

ROS_LOG_DIR=/tmp/rm_nav_real_ros_logs ros2 launch rm_nav_bringup bringup_real.launch.py \
  mode:=mapping lio:=super_lio nav_rviz:=False lio_rviz:=True
```

`mode:=mapping` 启动 SLAM Toolbox 在线建图，不加载 site06 旧地图。`world` 参数不会指定新地图文件名，也不会自动保存地图；建图结束后需另行调用地图保存服务，并检查生成的 YAML/PGM 文件。

## 角速度话题

- 给底盘发送角速度指令使用 `/cmd_vel`，消息类型为 `geometry_msgs/msg/Twist`，字段为 `angular.z`，单位是 `rad/s`。
- `/IMU_data` 是外置 IMU 的测量数据；`/livox/imu` 是 Livox 内置 IMU 的测量数据，不能当作底盘角速度指令话题。
- `/Odometry` 和 `/lio/imu/odom` 的 `twist.angular.z` 是估计出的当前角速度，可用于监测，不是控制指令。
- DWB 的 `acc_lim_theta`/`decel_lim_theta` 是角加速度约束；DWB 控制输出仍是速度指令，不是角加速度。

## 路径与串口通信脉络

- Nav2 局部路径由规划/控制链产生；`teb_path_sampler` 对局部路径采样后发布 `/local_plan_sampled`（`nav_msgs/msg/Path`）。路径点的 `header.frame_id` 由输入路径及实现决定，应运行时检查，不要预设一定是 `map` 或 `base_link`。
- 串口工程位于另一个工作区 `/home/mei/MEI_Lidar/tf_lisenser`。此前讨论过订阅采样路径并发送最多 5 个点，但串口通信是否与当前导航工作区代码版本同步，需分别检查两个仓库。
- 串口仓库曾配置 GitHub SSH，并使用 `ssh.github.com:443` 成功认证；不能据此假设之后所有提交均已推送。

## 工作区状态与协作注意

截至本文更新时，DWB 配置、实车半径调整和 site08 地图已提交为 `294f1ed` 并推送至 `wanghan1232/navigation` 的 `main` 分支。最近一次全工作区 `colcon build --symlink-install` 成功（19 个包）；构建时出现环境变量中缺失 TensorRT 路径的警告。工作区仍有 `src/rm_localization/FAST_LIO` 和 `src/rm_localization/point_lio` 两项未提交修改，不要覆盖、清理、重置或提交这些无关改动。尤其不要使用 `git reset --hard` 或批量清理构建目录，除非用户明确要求并确认范围。

映射节点为独立代码，不改 Super-LIO 算法源码；工作区其他既有改动仍需保留。

## 下一步建议

1. DWB 配置和 430 mm 车体半径已构建；实物启动前 source 最新工作区 `install/`，再用低速方式确认速度上限和轨迹评分效果。
2. 重启实物导航后对比 `/livox/lidar/pointcloud`、`/livox/lidar/pointcloud_filtered`、`/segmentation/obstacle` 和 `/scan`，确认车身点被滤除、旁边障碍仍保留。
3. 检查 `/Odometry` 发布者、`header.frame_id`、`child_frame_id` 和 `map -> odom -> base_link` TF 链；初始化 AMCL 后再检查 Nav2 生命周期。
4. 检查 `/cmd_vel_nav` 到 `/cmd_vel` 的平滑链路及底盘实际订阅者；检查 `/local_plan_sampled` 是否由 `teb_path_sampler` 发布（该采样节点仍独立存在于启动中）。
5. 在急停可控、低速、短距离条件下执行纯前进与纯侧移测试，确认里程计方向和 RViz 机器人朝向一致。
