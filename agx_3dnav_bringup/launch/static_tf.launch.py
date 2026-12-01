"""导航坐标系的静态 TF：base_footprint -> base_link -> livox_frame。

导航栈固定使用 map / odom / base_footprint / base_link / livox_frame，外参取自
robot_config（或同名 launch 参数）。
"""

import os
import sys

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot_config import declare_robot_arguments, robot_profile  # noqa: E402


def _static_transform(parent, child, xyz):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f'static_tf_{child.replace("/", "_")}',
        arguments=[
            '--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
            '--frame-id', parent,
            '--child-frame-id', child,
        ],
        output='screen',
    )


def _launch_setup(context, *args, **kwargs):
    profile = robot_profile(context)
    return [
        _static_transform(
            profile['base_footprint_frame'],
            profile['base_link_frame'],
            (0.0, 0.0, profile['base_link_height']),
        ),
        _static_transform(
            profile['base_link_frame'], profile['lidar_frame'], profile['lidar_xyz']),
    ]


def generate_launch_description():
    return LaunchDescription([
        *declare_robot_arguments(),
        OpaqueFunction(function=_launch_setup),
    ])
