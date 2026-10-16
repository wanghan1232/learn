##launch file
#from launch import LaunchDescription
#from launch_ros.actions import Node
#from ament_index_python.packages import get_package_share_directory
#import os
#
#def generate_launch_description():
#    config = os.path.join(
#        get_package_share_directory('hipnuc_imu'),
#        'config',
#        'hipnuc_config.yaml',
#   ),
#
#    return LaunchDescription([
#         Node(
#            package='hipnuc_imu',
#           executable='talker',
#            name='IMU_publisher',
#            parameters=[config],
#            output='screen',
#            ),
#        Node(
#            package='hipnuc_imu',
#            executable='listener',
#            output='screen'
#            ),
#        ])

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('hipnuc_imu'),
        'config',
        'hipnuc_config.yaml',
    )

    return LaunchDescription([
        Node(
            package='hipnuc_imu',
            executable='talker',
            name='IMU_publisher',
            parameters=[config],
            output='screen',

            # 保护机制：节点异常退出后自动重新拉起
            respawn=True,
            respawn_delay=2.0,
        ),

        Node(
            package='hipnuc_imu',
            executable='listener',
            name='IMU_listener',
            output='screen',

            # listener 也加保护，避免它异常退出后不再监听
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
