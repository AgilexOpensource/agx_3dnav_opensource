from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    chassis_frame = LaunchConfiguration('chassis_frame')

    declare_chassis_frame_arg = DeclareLaunchArgument(
        'chassis_frame',
        default_value='base_link',
        description='Chassis frame name')

    sensor_interface_node = Node(
        package='sensor_interface',
        executable='sensor_interface_node',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': True,
            'odometry_sub': '/aft_mapped_to_init',
            'chassis_frame': chassis_frame,
        }],
    )

    return LaunchDescription([
        declare_chassis_frame_arg,
        sensor_interface_node,
    ])
