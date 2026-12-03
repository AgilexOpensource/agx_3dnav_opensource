"""导航总入口：静态 TF + LIO + 全局重定位 + Nav2。

只负责导航本身，假设机器人底盘与雷达供电已经在运行。机器人相关的外参、
雷达网络、车体轮廓、Nav2 参数与底盘速度话题来自 robot_config（或同名 launch 参数）。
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot_config import as_bool, declare_robot_arguments, forward_robot_arguments  # noqa: E402


def _local_launch(name, launch_arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.dirname(os.path.abspath(__file__)), '/', name]),
        launch_arguments=launch_arguments.items(),
    )


def _launch_setup(context, *args, **kwargs):
    robot_arguments = forward_robot_arguments(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)

    actions = []
    if as_bool(LaunchConfiguration('static_tf').perform(context)):
        actions.append(_local_launch('static_tf.launch.py', robot_arguments))
    return actions + [
        _local_launch('lio.launch.py', {
            **robot_arguments,
            'mode': 'nav',
            'static_tf': 'false',
            'use_sim_time': use_sim_time,
            'livox_delay': LaunchConfiguration('livox_delay').perform(context),
            'fast_lio_delay': LaunchConfiguration('fast_lio_delay').perform(context),
        }),
        TimerAction(
            period=float(LaunchConfiguration('relocalization_delay').perform(context)),
            actions=[_local_launch('relocalization.launch.py', {
                'prior_pcd_file': LaunchConfiguration('prior_pcd_file').perform(context),
                'map_dir': LaunchConfiguration('map_dir').perform(context),
            })],
        ),
        TimerAction(
            period=float(LaunchConfiguration('nav2_delay').perform(context)),
            actions=[_local_launch('nav2.launch.py', {
                **robot_arguments,
                'use_sim_time': use_sim_time,
                'rviz': LaunchConfiguration('rviz').perform(context),
                'map': LaunchConfiguration('map').perform(context),
                'map_dir': LaunchConfiguration('map_dir').perform(context),
            })],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('static_tf', default_value='true',
                              description='发布 base_footprint -> base_link -> livox_frame；'
                                          '机器人 URDF 已提供时设为 false。'),
        DeclareLaunchArgument('map_dir', default_value='',
                              description='地图目录，空值使用 $ROS_HOME/agx_3dnav_bringup/maps。'),
        DeclareLaunchArgument('map', default_value='',
                              description='Nav2 地图 yaml，空值使用 map_dir 下的 map.yaml。'),
        DeclareLaunchArgument('prior_pcd_file', default_value='',
                              description='先验点云，空值使用 map_dir 下的 map.pcd。'),
        DeclareLaunchArgument('livox_delay', default_value='1.0'),
        DeclareLaunchArgument('fast_lio_delay', default_value='5.0'),
        DeclareLaunchArgument('relocalization_delay', default_value='12.0'),
        DeclareLaunchArgument('nav2_delay', default_value='14.0'),
        *declare_robot_arguments(),
        OpaqueFunction(function=_launch_setup),
    ])
