# 项目进度与交接说明

> 更新日期：2026-10-17  
> 用途：新对话开始时先读本文，再检查工作区实际状态；本文记录当前已知情况，不代表所有功能已在实物上验证。

## 项目概况

这是一个基于 ROS 2 Humble 的移动机器人导航/建图工作区。实物启动入口是 `rm_nav_bringup/bringup_real.launch.py`，导航使用 Nav2；工作区包含 FAST-LIO、Point-LIO、Super-LIO，以及 TEB 路径采样节点。

## 当前确认的运行结构

- 实物启动入口支持 `mode:=nav` 或 `mode:=mapping`，地图/场地由 `world:=<地图名>` 选择，LIO 由 `lio:=fastlio|pointlio|super_lio` 选择。
- 实物启动的 Super-LIO 分支同时启动 `hipnuc_imu` 的 `IMU_publisher` 和 `super_lio_node`。
- 当前 Super-LIO 分支把 `/lio/imu/odom` 重映射为 `/Odometry`。这是话题重命名，不会对位姿或速度向量做坐标变换。
- 当前已加入独立节点 `odom_axis_mapper`，仅用于 Super-LIO 实物分支：订阅 `/lio/imu/odom`，转换后发布 `/Odometry`，并广播修正后的 `odom -> base_link`。Super-LIO 自己的 `/tf` 在该分支重映射至 `/lio/tf`，避免未转换 TF 与转换 TF 重复。
- Nav2 启动文件会启动 `teb_path_sampler`。配置输出话题为 `/local_plan_sampled`；该节点从局部规划路径采样点。导航没有启动时，或没有收到规划路径时，话题可能没有可用点。
- `fixed_path_sampler` 是另一套节点，不应与 `teb_path_sampler` 混为一谈。需要以实际运行节点/话题检查为准。

## 地图坐标

`src/rm_nav_bringup/map/site02.yaml` 元数据：

```yaml
image: site02.pgm
mode: trinary
resolution: 0.05
origin: [-13.2, -12.4, 0]
```

因此 site02 是 ROS `map` 坐标系下的二维占据栅格地图，分辨率为 0.05 米/格，地图原点位姿为 x=-13.2 米、y=-12.4 米、偏航角 0。地图坐标轴与 ROS 平面坐标约定对齐：x 向右、y 向上。此原点是地图栅格原点，不是机器人初始位姿。site03 当前元数据与 site02 相同；启动时仍需确认相应 `.pgm` 文件存在。

## Super-LIO 与坐标问题（未完成实物验证）

用户已更正此前提供的信息：IMU 的 +x 是机器人右方、+y 是机器人前方；ROS/Nav2 常规 `base_link` 则是 +x 前方、+y 左方。此前直接将 `/lio/imu/odom` 重映射成 `/Odometry` 并标记为 `base_link` 不正确。现通过独立节点将 IMU 轴转换成 `base_link` 轴，不修改 Super-LIO 源码。

重要区别：

- `odom_axis_mapper` 假设 IMU 与底盘中心位置重合；它不变换 `odom` 下的位置，只把姿态右乘固定 +90° yaw，并将 twist 分量从 IMU 轴换到 `base_link` 轴（`base_x=imu_y`、`base_y=-imu_x`）。这属于坐标表达转换，不是额外的速度补偿。
- 这一实现已完成构建，但尚未在实物上验证。需确认 URDF 的 `base_link` 轴定义、IMU 与底盘原点偏移、Super-LIO 实际 TF 输出与 AMCL 的 `map -> odom` 链。
- 启动后应检查 `/Odometry`、`/lio/tf`、`/tf`、`/tf_static` 与 frame_id，并分别低速测试机器人纯前进和纯侧移，确认里程计变化及 RViz 方向一致。
- 实物运动测试需确保急停可用、周边留有空间；每次只验证一个方向。

## 曾使用的实物已有地图启动命令

以下是历史上使用过的启动形式。启动前先确认工作区已构建、环境已 source、雷达/IMU 与底盘处于可运行状态，并停止重复的导航实例：

```bash
cd /home/mei/pb_rmsimulation
source /opt/ros/humble/setup.bash
source install/setup.bash

ROS_LOG_DIR=/tmp/rm_nav_real_ros_logs ros2 launch rm_nav_bringup bringup_real.launch.py \
  mode:=nav localization:=amcl world:=site03 lio:=super_lio \
  nav_rviz:=True lio_rviz:=False
```

切换 site02 时，将 `world:=site03` 改成 `world:=site02`。启动后需要在 RViz 用 “2D Pose Estimate” 设置 AMCL 初始位姿。此命令只是历史使用命令；运行前应再次核对启动文件、安装空间是否为最新构建，尤其是有未提交改动时。

## 路径与串口通信脉络

- Nav2 局部路径由规划/控制链产生；`teb_path_sampler` 对局部路径采样后发布 `/local_plan_sampled`（`nav_msgs/msg/Path`）。路径点的 `header.frame_id` 由输入路径及实现决定，应运行时检查，不要预设一定是 `map` 或 `base_link`。
- 串口工程位于另一个工作区 `/home/mei/MEI_Lidar/tf_lisenser`。此前讨论过订阅采样路径并发送最多 5 个点，但串口通信是否与当前导航工作区代码版本同步，需分别检查两个仓库。
- 串口仓库曾配置 GitHub SSH，并使用 `ssh.github.com:443` 成功认证；不能据此假设之后所有提交均已推送。

## 工作区状态与协作注意

截至本文更新时，工作区存在多处用户未提交修改和未跟踪文件，包括构建/保存脚本、FAST-LIO/Point-LIO、实物与仿真参数、RViz 配置、仿真二进制及地图文件。开始新任务前先运行 `git status --short`，不要覆盖、清理、重置或提交无关改动。尤其不要使用 `git reset --hard` 或批量清理构建目录，除非用户明确要求并确认范围。

映射节点为独立代码，不改 Super-LIO 算法源码；工作区其他既有改动仍需保留。

## 下一步建议

1. 已构建 `rm_navigation` 与 `rm_nav_bringup`；实物启动前 source 最新工作区 `install/`。
2. 重新启动实物导航，检查 `/Odometry` 发布者应为 `odom_axis_mapper`，以及 `/Odometry` frame、TF 链和 `/local_plan_sampled`。
3. 在安全条件下执行纯前进与纯侧移测试，确认方向变换正确；若 IMU 原点不与底盘中心重合，还需加入经过确认的平移外参。
