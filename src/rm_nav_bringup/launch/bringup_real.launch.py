import os
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, GroupAction, TimerAction
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals, IfCondition


def generate_launch_description():
    # 获取启动文件目录。
    rm_nav_bringup_dir = get_package_share_directory('rm_nav_bringup')
    navigation2_launch_dir = os.path.join(get_package_share_directory('rm_navigation'), 'launch')

    # 创建启动配置变量。
    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_lio_rviz = LaunchConfiguration('lio_rviz')
    use_nav_rviz = LaunchConfiguration('nav_rviz')

    ################################ 机器人描述参数开始 ################################
    launch_params = yaml.safe_load(open(os.path.join(
    get_package_share_directory('rm_nav_bringup'), 'config', 'reality', 'measurement_params_real.yaml')))
    robot_description = Command(['xacro ', os.path.join(
    get_package_share_directory('rm_nav_bringup'), 'urdf', 'sentry_robot_real.xacro'),
    ' xyz:=', launch_params['base_link2livox_frame']['xyz'], ' rpy:=', launch_params['base_link2livox_frame']['rpy']])
    ################################ 机器人描述参数结束 ###############################

    ############################ 地面分割参数开始 ############################
    segmentation_params = os.path.join(rm_nav_bringup_dir, 'config', 'reality', 'segmentation_real.yaml')
    ############################ 地面分割参数结束 ############################

    ################################ FAST-LIO 参数开始 ##############################
    fastlio_mid360_params = os.path.join(rm_nav_bringup_dir, 'config', 'reality', 'fastlio_mid360_real.yaml')
    fastlio_rviz_cfg_dir = os.path.join(rm_nav_bringup_dir, 'rviz', 'fastlio.rviz')
    ################################ FAST-LIO 参数结束 ##############################

    ################################ Point-LIO 参数开始 #############################
    pointlio_mid360_params = os.path.join(rm_nav_bringup_dir, 'config', 'reality', 'pointlio_mid360_real.yaml')
    pointlio_rviz_cfg_dir = os.path.join(rm_nav_bringup_dir, 'rviz', 'pointlio.rviz')
    ################################ Point-LIO 参数结束 #############################

    ################################ Super-LIO 参数开始 ##############################
    super_lio_params = os.path.join(
        get_package_share_directory('super_lio'), 'config', 'livox_360.yaml')
    super_lio_rviz_cfg_dir = os.path.join(
        get_package_share_directory('super_lio'), 'rviz', 'lio.rviz')
    hipnuc_imu_params = os.path.join(
        get_package_share_directory('hipnuc_imu'), 'config', 'hipnuc_config.yaml')
    ################################ Super-LIO 参数结束 ##############################

    ################################ 建图与定位参数开始 ##############################
    slam_toolbox_map_dir = PathJoinSubstitution([rm_nav_bringup_dir, 'map', world])
    slam_toolbox_localization_file_dir = os.path.join(rm_nav_bringup_dir, 'config', 'reality', 'mapper_params_localization_real.yaml')
    slam_toolbox_mapping_file_dir = os.path.join(rm_nav_bringup_dir, 'config', 'reality', 'mapper_params_online_async_real.yaml')
    ################################ 建图与定位参数结束 ##############################

    ################################ Nav2 参数开始 ###################################
    nav2_map_dir = PathJoinSubstitution([rm_nav_bringup_dir, 'map', world]), ".yaml"
    nav2_params_file_dir = os.path.join(rm_nav_bringup_dir, 'config', 'reality', 'nav2_params_real.yaml')
    ################################ Nav2 参数结束 ###################################

    ################################ ICP 配准参数开始 ###############################
    icp_pcd_dir = PathJoinSubstitution([rm_nav_bringup_dir, 'PCD', world]), ".pcd"
    icp_registration_params_dir = os.path.join(rm_nav_bringup_dir, 'config', 'simulation', 'icp_registration_sim.yaml')
    ################################ ICP 配准参数结束 ###############################

    ############################ 点云降采样参数开始 ############################
    pointcloud_downsampling_config_dir = os.path.join(rm_nav_bringup_dir, 'config', 'reality', 'pointcloud_downsampling_real.yaml')
    ############################ 点云降采样参数结束 ############################

    ####################### Livox 驱动参数开始 #######################
    xfer_format   = 4    # 数据格式：0 点云、1 Livox 自定义消息、2 PCL 消息、3 IMU、4 全部消息
    multi_topic   = 0    # 0 表示雷达共用话题，1 表示每台雷达使用独立话题
    data_src      = 0    # 0 表示使用雷达数据
    publish_freq  = 10.0 # 发布频率，可设为 5、10、20、50 Hz 等
    output_type   = 0
    frame_id      = 'livox_frame'
    lvx_file_path = '/home/livox/livox_test.lvx'
    cmdline_bd_code = 'livox0000000001'

    cur_path = os.path.split(os.path.realpath(__file__))[0] + '/'
    cur_config_path = cur_path + '../config'
    user_config_path = os.path.join(cur_config_path, 'reality', 'MID360_config.json')

    livox_ros2_params = [
        {"xfer_format": xfer_format},
        {"multi_topic": multi_topic},
        {"data_src": data_src},
        {"publish_freq": publish_freq},
        {"output_data_type": output_type},
        {"frame_id": frame_id},
        {"lvx_file_path": lvx_file_path},
        {"user_config_path": user_config_path},
        {"cmdline_input_bd_code": cmdline_bd_code}
    ]
    ####################### Livox 驱动参数结束 #######################

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False',
        description='Use reality (Gazebo) clock if true')

    declare_use_lio_rviz_cmd = DeclareLaunchArgument(
        'lio_rviz',
        default_value='False',
        description='Visualize the selected LIO output if true')
    
    declare_nav_rviz_cmd = DeclareLaunchArgument(
        'nav_rviz',
        default_value='True',
        description='Visualize navigation2 if true')

    declare_enable_fake_vel_transform_cmd = DeclareLaunchArgument(
        'enable_fake_vel_transform',
        default_value='False',
        description='Enable chassis velocity transformation (requires Nav2 base_link_fake configuration)')

    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value='328',
        description='Select world (map file, pcd file, world file share the same name prefix as the this parameter)')

    declare_mode_cmd = DeclareLaunchArgument(
        'mode',
        default_value='',
        description='Choose mode: nav, mapping')
    
    declare_LIO_cmd = DeclareLaunchArgument(
        'lio',
        default_value='fastlio',
        description='Choose lio algorithm: fastlio, pointlio or super_lio')

    declare_localization_cmd = DeclareLaunchArgument(
        'localization',
        default_value='',
        description='Choose localization method: slam_toolbox, amcl, icp')

    start_robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description
        }],
        output='screen'
    )

    # 添加启动动作。
    start_livox_ros_driver2_node = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=livox_ros2_params
    )

    bringup_imu_complementary_filter_node = Node(
        package='imu_complementary_filter',
        executable='complementary_filter_node',
        name='complementary_filter_gain_node',
        output='screen',
        parameters=[
            {'do_bias_estimation': True},
            {'do_adaptive_gain': True},
            {'use_mag': False},
            {'gain_acc': 0.01},
            {'gain_mag': 0.01},
        ],
        remappings=[
            ('/imu/data_raw', '/livox/imu'),
        ]
    )

    bringup_robot_body_cloud_filter_node = Node(
        package='rm_navigation',
        executable='robot_body_cloud_filter',
        name='robot_body_cloud_filter',
        output='screen',
        parameters=[{
            'input_topic': '/livox/lidar/pointcloud',
            'output_topic': '/livox/lidar/pointcloud_filtered',
            'min_x_imu': -0.25,
            'max_x_imu': 0.25,
            # 车尾实测边界约为 0.35 米，增加 3 厘米裕量以去除后角车身回波。
            'min_y_imu': -0.38,
            'max_y_imu': 0.15,
            'min_z': -0.32,
            'max_z': 0.26,
            'rear_corner_start_y_imu': -0.25,
            'rear_corner_min_x_imu': -0.30,
            'rear_corner_max_x_imu': 0.30,
            'rear_corner_min_y_imu': -0.43,
            'right_rear_min_x_imu': 0.25,
            'right_rear_max_x_imu': 0.33,
            'right_rear_min_y_imu': -0.46,
            'right_rear_max_y_imu': -0.25,
            'lidar_to_imu_x_sign': -1.0,
            'lidar_to_imu_y_sign': -1.0,
            'lidar_to_imu_z_sign': 1.0,
        }],
    )

    bringup_linefit_ground_segmentation_node = Node(
        package='linefit_ground_segmentation_ros',
        executable='ground_segmentation_node',
        output='screen',
        parameters=[segmentation_params]
    )

    bringup_pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        remappings=[('cloud_in',  ['/segmentation/obstacle']),
                    ('scan',  ['/scan'])],
        parameters=[{
            'target_frame': 'livox_frame',
            'transform_tolerance': 0.01,
            'min_height': -1.0,
            'max_height': 0.1,
            'angle_min': -3.14159,  # 最小扫描角度为 -π
            'angle_max': 3.14159,   # 最大扫描角度为 π
            'angle_increment': 0.0043,  # 角度分辨率约为 π/360
            'scan_time': 0.3333,
            'range_min': 0.45,
            'range_max': 10.0,
            'use_inf': True,
            'inf_epsilon': 1.0
        }],
        name='pointcloud_to_laserscan'
    )

    bringup_LIO_group = GroupAction([
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            # 参数参考 sentry_robot.xacro 中的 livox_joint。
            arguments=[
                # 里程计变换由 LIO 的里程计发布函数提供，以下参数无需设置。
                # '--x', '0.0',
                # '--y', '0.0',
                # '--z', '0.0',
                # '--roll', '0.0',
                # '--pitch', '0.0',
                # '--yaw', '0.0',
                '--frame-id', 'odom',
                '--child-frame-id', 'lidar_odom'
            ],
        ),

        GroupAction(
            condition = LaunchConfigurationEquals('lio', 'fastlio'),
            actions=[
            Node(
                package='fast_lio',
                executable='fastlio_mapping',
                parameters=[
                    fastlio_mid360_params,
                    {use_sim_time: use_sim_time}
                ],
                output='screen'
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-d', fastlio_rviz_cfg_dir],
                condition = IfCondition(use_lio_rviz),
            ),
        ]),

        GroupAction(
            condition = LaunchConfigurationEquals('lio', 'pointlio'),
            actions=[
            Node(
                package='point_lio',
                executable='pointlio_mapping',
                name='laserMapping',
                output='screen',
                parameters=[
                    pointlio_mid360_params,
                    {'use_sim_time': use_sim_time,
                    'use_imu_as_input': False,  # 设为 True 时，Point-LIO 将使用 IMU 作为输入
                    'prop_at_freq_of_imu': True,
                    'check_satu': True,
                    'init_map_size': 10,
                    'point_filter_num': 3,  # 点云抽样间隔可选 1 或 3
                    'space_down_sample': True,
                    'filter_size_surf': 0.5,  # 平面滤波尺寸可选 0.5、0.3、0.2、0.15 或 0.1
                    'filter_size_map': 0.5,  # 地图滤波尺寸可选 0.5、0.3、0.15 或 0.1
                    'ivox_nearby_type': 6,   # 邻域类型可选 0、6、18 或 26
                    'runtime_pos_log_enable': False}
                ],
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-d', pointlio_rviz_cfg_dir],
                condition = IfCondition(use_lio_rviz),
            )
        ]),

        GroupAction(
            condition=LaunchConfigurationEquals('lio', 'super_lio'),
            actions=[
                Node(
                    package='hipnuc_imu',
                    executable='talker',
                    name='IMU_publisher',
                    parameters=[hipnuc_imu_params],
                    output='screen',
                    respawn=True,
                    respawn_delay=2.0,
                ),
                Node(
                    package='super_lio',
                    executable='super_lio_node',
                    name='super_lio_node',
                    parameters=[
                        super_lio_params,
                        {'use_sim_time': use_sim_time},
                    ],
                    remappings=[('/tf', '/lio/tf')],
                    output='screen',
                ),
                Node(
                    package='rm_navigation',
                    executable='odom_axis_mapper',
                    name='odom_axis_mapper',
                    output='screen',
                    parameters=[{'use_sim_time': use_sim_time}],
                ),
                Node(
                    package='rviz2',
                    executable='rviz2',
                    arguments=['-d', super_lio_rviz_cfg_dir],
                    condition=IfCondition(use_lio_rviz),
                ),
            ]
        )
    ])

    start_localization_group = GroupAction(
        condition = LaunchConfigurationEquals('mode', 'nav'),
        actions=[
            Node(
                condition = LaunchConfigurationEquals('localization', 'slam_toolbox'),
                package='slam_toolbox',
                executable='localization_slam_toolbox_node',
                name='slam_toolbox',
                parameters=[
                    slam_toolbox_localization_file_dir,
                    {'use_sim_time': use_sim_time,
                    'map_file_name': slam_toolbox_map_dir,
                    'map_start_pose': [0.0, 0.0, 0.0]}
                ],
            ),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(navigation2_launch_dir,'localization_amcl_launch.py')),
                condition = LaunchConfigurationEquals('localization', 'amcl'),
                launch_arguments = {
                    'use_sim_time': use_sim_time,
                    'params_file': nav2_params_file_dir,
                    'map': nav2_map_dir}.items()
            ),

            TimerAction(
                period=7.0,
                actions=[
                    Node(
                        condition=LaunchConfigurationEquals('localization', 'icp'),
                        package='icp_registration',
                        executable='icp_registration_node',
                        output='screen',
                        parameters=[
                            icp_registration_params_dir,
                            {'use_sim_time': use_sim_time,
                                'pcd_path': icp_pcd_dir}
                        ],
                        # ICP 调试日志级别设置示例。
                    )
                ]
            ),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(navigation2_launch_dir, 'map_server_launch.py')),
                condition = LaunchConfigurationNotEquals('localization', 'slam_toolbox'),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'map': nav2_map_dir,
                    'params_file': nav2_params_file_dir,
                    'container_name': 'nav2_container'}.items())
        ]
    )

    bringup_fake_vel_transform_node = Node(
        condition=IfCondition(LaunchConfiguration('enable_fake_vel_transform')),
        package='fake_vel_transform',
        executable='fake_vel_transform_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'spin_speed': 0.0 # 角速度，单位为弧度每秒
        }]
    )

    start_mapping = Node(
        condition = LaunchConfigurationEquals('mode', 'mapping'),
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            slam_toolbox_mapping_file_dir,
            {'use_sim_time': use_sim_time,}
        ],
    )

    start_navigation2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation2_launch_dir, 'bringup_rm_navigation.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': nav2_map_dir,
            'params_file': nav2_params_file_dir,
            'nav_rviz': use_nav_rviz}.items()
    )

    ld = LaunchDescription()

    # 声明启动参数。
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_lio_rviz_cmd)
    ld.add_action(declare_nav_rviz_cmd)
    ld.add_action(declare_enable_fake_vel_transform_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_mode_cmd)
    ld.add_action(declare_localization_cmd)
    ld.add_action(declare_LIO_cmd)
    
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(bringup_imu_complementary_filter_node)
    ld.add_action(bringup_robot_body_cloud_filter_node)
    ld.add_action(bringup_linefit_ground_segmentation_node)
    ld.add_action(bringup_pointcloud_to_laserscan_node)
    ld.add_action(bringup_LIO_group)
    ld.add_action(start_localization_group)
    ld.add_action(bringup_fake_vel_transform_node)
    ld.add_action(start_mapping)
    ld.add_action(start_navigation2)

    return ld
