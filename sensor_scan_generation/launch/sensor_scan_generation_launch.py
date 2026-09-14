import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # config = os.path.join(
    #     get_package_share_directory('lio_interface'), 'config', 'static_tf.yaml')
    chassis_frame = LaunchConfiguration('chassis_frame')

    declare_chassis_frame_arg = DeclareLaunchArgument(
        'chassis_frame',
        default_value='base_link',
        description='Chassis frame name')

    sensor_scan_generation_node = Node(
        package='sensor_scan_generation',
        executable='sensor_scan_generation_node',
        namespace='',
        output='screen',
        emulate_tty=True,  # 开启提示颜色
        parameters=[{
            'use_sim_time': False,
            'chassis_frame': chassis_frame,
        }],
    )

    return LaunchDescription([
        declare_chassis_frame_arg,
        sensor_scan_generation_node,
    ])
