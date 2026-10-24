# PB RM Simulation

基于 ROS 2 Humble 的移动机器人导航与建图工作区，面向全向底盘、Livox MID360 雷达和外置 IMU。工作区同时包含 Gazebo 仿真、实物导航、实时建图、Nav2、Super-LIO、FAST-LIO、Point-LIO、TEB 控制器以及路径采样和串口通信配套程序。

## 1. 当前功能

- `rm_nav_bringup/bringup_sim.launch.py`：Gazebo 仿真启动入口。
- `rm_nav_bringup/bringup_real.launch.py`：实物启动入口。
- 实物支持 `mode:=nav` 已有地图导航和 `mode:=mapping` 实时建图。
- 实物支持 `lio:=super_lio`、`lio:=fastlio`、`lio:=pointlio`。
- 实物的 `super_lio` 分支会启动外置 IMU、Super-LIO 和里程计坐标轴转换节点。
- 实物障碍物感知链包含车身点云过滤器，过滤后的点云话题为 `/livox/lidar/pointcloud_filtered`。
- 实物 Nav2 使用 TEB 控制器；`teb_path_sampler` 从局部路径 `/local_plan` 采样最多 5 个点并发布 `/local_plan_sampled`。

## 2. 目录结构

```text
src/
├── rm_nav_bringup/       实物/仿真启动文件、地图、参数、RViz 配置
├── rm_navigation/        Nav2 配置、TEB 控制器、路径采样和辅助节点
├── rm_localization/      FAST-LIO、Point-LIO
├── super_lio/             Super-LIO
├── hipnuc_imu/            外置 IMU 驱动
├── rm_driver/             Livox 驱动
├── rm_perception/         地面分割、点云转 LaserScan
└── rm_simulation/         Gazebo 仿真资源
```

地图放在 `src/rm_nav_bringup/map/`，点云地图放在 `src/rm_nav_bringup/PCD/`。已有地图导航时，`world` 参数使用地图文件名前缀，例如 `site04` 对应 `site04.yaml` 和 `site04.pgm`。

当前工作区包含以下实物栅格地图：`site01`、`site02`、`site03`、`site04`。地图元数据中的 `resolution` 和 `origin` 以对应 YAML 文件为准。

## 3. 环境与编译

环境要求：Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11（仿真时需要）。

```bash
cd /home/mei/pb_rmsimulation
source /opt/ros/humble/setup.bash

rosdep install -r --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install
source install/setup.bash
```

修改地图、启动文件或参数后，至少重新构建对应包；地图文件需要重新安装到 `install` 空间后，启动文件才能通过 `get_package_share_directory()` 找到：

```bash
colcon build --packages-select rm_nav_bringup --symlink-install
source install/setup.bash
```

检查地图是否已安装：

```bash
ls install/rm_nav_bringup/share/rm_nav_bringup/map/site04.yaml
```

## 4. 仿真启动

实时建图：

```bash
cd /home/mei/pb_rmsimulation
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch rm_nav_bringup bringup_sim.launch.py \
  world:=RMUL \
  mode:=mapping \
  lio:=fastlio \
  lio_rviz:=False \
  nav_rviz:=True
```

已有地图导航：

```bash
ros2 launch rm_nav_bringup bringup_sim.launch.py \
  world:=RMUL \
  mode:=nav \
  localization:=slam_toolbox \
  lio:=fastlio \
  lio_rviz:=False \
  nav_rviz:=True
```

仿真场地通常使用 `RMUL` 或 `RMUC`。仿真控制器和参数以仿真配置为准，实物的 Super-LIO 和车身过滤参数不会自动用于仿真。

## 5. 实物实时建图

启动实物、外置 IMU、Livox MID360、Super-LIO 和实时建图：

```bash
cd /home/mei/pb_rmsimulation
source /opt/ros/humble/setup.bash
source install/setup.bash

ROS_LOG_DIR=/tmp/rm_nav_mapping_ros_logs ros2 launch \
  rm_nav_bringup bringup_real.launch.py \
  mode:=mapping \
  world:=site04 \
  lio:=super_lio \
  nav_rviz:=True \
  lio_rviz:=False
```

建图结束后保存二维栅格地图：

```bash
cd /home/mei/pb_rmsimulation
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run nav2_map_server map_saver_cli \
  -f src/rm_nav_bringup/map/site05
```

上述命令会生成 `site05.pgm` 和 `site05.yaml`。也可以使用工作区中的脚本：

```bash
bash ./save_grid_map.sh site05
```

## 6. 实物已有地图导航

以 `site04` 地图启动：

```bash
cd /home/mei/pb_rmsimulation
source /opt/ros/humble/setup.bash
source install/setup.bash

ROS_LOG_DIR=/tmp/rm_nav_real_ros_logs ros2 launch \
  rm_nav_bringup bringup_real.launch.py \
  mode:=nav \
  localization:=amcl \
  world:=site04 \
  lio:=super_lio \
  nav_rviz:=True \
  lio_rviz:=False
```

启动后在 RViz 中完成以下操作：

1. 将 `Global Options -> Fixed Frame` 设置为 `map`。
2. 点击 `2D Pose Estimate`，在地图上设置机器人初始位置和朝向。
3. 使用 `2D Goal Pose` 发送短距离目标进行低速测试。

切换地图时只需把 `world:=site04` 改成其他地图名，并确保对应的 `.yaml` 和 `.pgm` 已安装到 `install/rm_nav_bringup/share/rm_nav_bringup/map/`。

## 7. 实物数据流

### 7.1 雷达、车身过滤与障碍物感知

```text
/livox/lidar/pointcloud
        │
        ▼
robot_body_cloud_filter
        │
        └── /livox/lidar/pointcloud_filtered
                         │
                         ▼
              ground_segmentation_node
                         │
                         ├── /segmentation/ground
                         └── /segmentation/obstacle
                                      │
                                      ▼
                                    /scan
                                      │
                                      ▼
                            Nav2 local_costmap
```

车身过滤器只影响障碍物感知链。Super-LIO 仍使用原始 Livox 点云进行定位和建图。

车身过滤器根据 MID360 外参将原始雷达坐标的 x、y 轴转换到 IMU 轴向，再按实测车身范围过滤。当前过滤参数位于 `src/rm_nav_bringup/launch/bringup_real.launch.py`。扩大过滤范围时，要同时检查车身边缘残点和贴近车身的真实障碍物是否被误删。

### 7.2 Super-LIO、里程计与 TF

Super-LIO 原始里程计主要来自 `/lio/imu/odom`。实物启动中由 `odom_axis_mapper` 做独立坐标表达转换后发布 `/Odometry`，供 Nav2 使用；不修改 Super-LIO 源码。

机器人实际 IMU 轴向为：IMU `+x` 向机器人右侧，IMU `+y` 向机器人前方。ROS/Nav2 的 `base_link` 约定为：`+x` 向前，`+y` 向左。转换节点将两套轴向对齐，并发布 Nav2 所需的 `odom -> base_link` TF。

导航所需 TF 链为：

```text
map -> odom -> base_link
```

其中 `map -> odom` 由 AMCL 提供，`odom -> base_link` 由里程计转换链提供。Super-LIO 自身的 TF 在实物分支重映射到 `/lio/tf`，避免与修正后的 TF 重复发布。

### 7.3 路径采样与串口

实物 Nav2 启动时会启动 `teb_path_sampler`：

```text
/local_plan  ──> teb_path_sampler ──> /local_plan_sampled
```

输出类型为 `nav_msgs/msg/Path`，默认最多采样 5 个路径点，覆盖前方约 1 米，并转换到 `base_link`。路径为空时，`/local_plan_sampled` 也可能发布空路径。

底盘串口工程位于另一个工作区 `/home/mei/MEI_Lidar/tf_lisenser`。它负责订阅采样路径并按已有串口协议发送给下位机；修改串口工程后需要在该工作区单独构建和运行。

## 8. 常用检查命令

查看节点：

```bash
ros2 node list
ros2 node info /super_lio_node
ros2 node info /teb_path_sampler
ros2 node info /robot_body_cloud_filter
```

查看关键话题：

```bash
ros2 topic list | grep -E 'map|Odometry|local_plan|pointcloud|segmentation|scan'
ros2 topic echo /map --once
ros2 topic echo /Odometry --once
ros2 topic echo /local_plan_sampled --once
```

检查生命周期和 TF：

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_tools view_frames
```

如果 RViz 的 Fixed Frame 中没有 `map`，先检查 `/map_server` 是否为 `active`、`/map` 是否有数据，以及是否已在 RViz 使用 `2D Pose Estimate` 设置 AMCL 初始位姿。

检查车身过滤效果时，在 RViz 分别显示：

- `/livox/lidar/pointcloud`：原始点云；
- `/livox/lidar/pointcloud_filtered`：过滤后的点云；
- `/segmentation/obstacle`：进入障碍物分割输出的点云。

建议将点云显示 Size 设置为 `0.02`，逐个开关显示，避免多个点云叠加后无法判断残留点来自哪个阶段。

## 9. 已知限制

- 实物 Super-LIO 轴向转换和车身点云过滤需要在实际底盘上继续做低速前进、侧移和近障碍验证。
- 启动前要确认当前工作区已经重新构建并执行 `source install/setup.bash`；只修改 `src` 不会自动更新已安装的启动文件和地图。
- AMCL 已有地图导航必须设置初始位姿，否则可能看不到完整的 `map -> odom -> base_link` TF 链。
- 不要把 `fixed_path_sampler` 和 `teb_path_sampler` 混用；当前 Nav2 启动链使用的是 `teb_path_sampler`。
- 不要把 `build/`、`install/`、`log/` 或运行时录包加入版本控制。

## 10. 版本提交

当前主要功能提交包括：

- `1117a1f`：纳入 TEB 规划器源码；
- `03a7e89`：切换 TEB 路径采样器并转换到底盘坐标系；
- `fe86ecc`：接入 Super-LIO 和外置 IMU 实物启动；
- `f198ac7`：修正 Super-LIO 坐标轴并接入 Nav2；
- `91b2129`：增加车身点云过滤。

提交前先检查：

```bash
git status --short
git diff --check
```

保持提交范围聚焦，地图、参数和硬件配置的改动应在提交说明中明确写出。
