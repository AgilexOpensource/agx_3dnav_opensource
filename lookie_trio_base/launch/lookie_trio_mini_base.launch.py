from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('port_name', default_value='can_chassis'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('odom_topic_name', default_value='odom'),
        DeclareLaunchArgument('is_lookie_trio_mini', default_value='true'),
        DeclareLaunchArgument('is_omni_wheel', default_value='false'),
        DeclareLaunchArgument('simulated_robot', default_value='false'),
        DeclareLaunchArgument('control_rate', default_value='50'),
        DeclareLaunchArgument('battery_voltage_scale', default_value='0.1'),
        DeclareLaunchArgument('shared_actuator_low_state', default_value='true'),
        DeclareLaunchArgument('motor_temperature_scale', default_value='-1.0'),
    ]

    node = Node(
        package='lookie_trio_base',
        executable='lookie_trio_base_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            name: LaunchConfiguration(name)
            for name in (
                'use_sim_time',
                'port_name',
                'odom_frame',
                'base_frame',
                'odom_topic_name',
                'is_lookie_trio_mini',
                'is_omni_wheel',
                'simulated_robot',
                'control_rate',
                'battery_voltage_scale',
                'shared_actuator_low_state',
                'motor_temperature_scale',
            )
        }],
    )

    return LaunchDescription(arguments + [node])
