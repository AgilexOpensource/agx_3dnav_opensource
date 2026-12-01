"""建图：MID360 + FAST-LIO（进程内扫描）+ SLAM Toolbox + RViz。

扫描、底盘里程计与 TF 都由 FAST-LIO
在进程内生成，只有 SLAM Toolbox 发布 /map，避免与静态 map_server 混用。
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot_config import (  # noqa: E402
    as_bool,
    declare_robot_arguments,
    forward_robot_arguments,
    share_path,
    value_or,
)


def _local_launch(name, launch_arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.dirname(os.path.abspath(__file__)), '/', name]),
        launch_arguments=launch_arguments.items(),
    )


def _launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    robot_arguments = forward_robot_arguments(context)

    actions = []
    if as_bool(LaunchConfiguration('static_tf').perform(context)):
        actions.append(_local_launch('static_tf.launch.py', robot_arguments))
    actions += [
        _local_launch('lio.launch.py', {
            **robot_arguments,
            'mode': 'mapping',
            'legacy_scan': LaunchConfiguration('legacy_scan').perform(context),
            'static_tf': 'false',
            'use_sim_time': use_sim_time,
            'livox_delay': LaunchConfiguration('livox_delay').perform(context),
            'fast_lio_delay': LaunchConfiguration('fast_lio_delay').perform(context),
            'lio_interface_delay': LaunchConfiguration('lio_interface_delay').perform(context),
        }),
        TimerAction(
            period=float(LaunchConfiguration('slam_delay').perform(context)),
            actions=[Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[
                    value_or(LaunchConfiguration('slam_params_file').perform(context),
                             share_path('config', 'slam_toolbox_params.yaml')),
                    {'use_sim_time': as_bool(use_sim_time)},
                ],
            )],
        ),
    ]

    if as_bool(LaunchConfiguration('rviz').perform(context)):
        actions.append(TimerAction(
            period=float(LaunchConfiguration('rviz_delay').perform(context)),
            actions=[Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', share_path('rviz', 'slambox.rviz')],
            )],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('static_tf', default_value='true',
                              description='发布 base_footprint -> base_link -> livox_frame；'
                                          '机器人 URDF 已提供时设为 false。'),
        DeclareLaunchArgument('legacy_scan', default_value='false',
                              description='改用 lio_interface + sensor_scan_generation 生成扫描。'),
        DeclareLaunchArgument('slam_params_file', default_value='',
                              description='SLAM Toolbox 参数，空值使用包内配置。'),
        DeclareLaunchArgument('livox_delay', default_value='1.0'),
        DeclareLaunchArgument('fast_lio_delay', default_value='5.0'),
        DeclareLaunchArgument('lio_interface_delay', default_value='7.0'),
        DeclareLaunchArgument('slam_delay', default_value='11.0'),
        DeclareLaunchArgument('rviz_delay', default_value='13.0'),
        *declare_robot_arguments(),
        OpaqueFunction(function=_launch_setup),
    ])
