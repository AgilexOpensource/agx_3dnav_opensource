"""全局重定位（KISS-Matcher）+ map->odom TF 广播。

先验点云默认取 map_dir（空值为 $ROS_HOME/agx_3dnav_bringup/maps）下的 map.pcd，
可用 prior_pcd_file 直接指定。
重定位成功后在 /localization/map_to_odom 发布位姿，map_odom_tf_broadcaster
据此发布 map->odom，Nav2 的 gate 节点再放行导航。
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot_config import map_file, value_or  # noqa: E402


def _launch_setup(context, *args, **kwargs):
    params_file = value_or(
        LaunchConfiguration('params_file').perform(context),
        os.path.join(
            get_package_share_directory('global_relocalization_kiss_matcher'),
            'config',
            'global_kiss_matcher_relocalization.yaml',
        ),
    )
    prior_pcd_file = map_file(context, 'prior_pcd_file', 'map.pcd')
    if not os.path.isfile(prior_pcd_file):
        raise RuntimeError(f'先验点云不存在：{prior_pcd_file}（先建图并运行 scripts/save_map.sh，'
                           '或用 map_dir:= / prior_pcd_file:= 指定）')

    # 重定位节点在根命名空间运行，TF 必须落到全局 /tf。
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    return [
        Node(
            package='global_relocalization_kiss_matcher',
            executable='global_kiss_matcher_relocalization_exec',
            namespace='',
            output='screen',
            emulate_tty=True,
            remappings=remappings,
            parameters=[params_file, {'prior_pcd_file': prior_pcd_file}],
        ),
        Node(
            package='global_relocalization_kiss_matcher',
            executable='map_odom_tf_broadcaster',
            output='screen',
            remappings=remappings,
            parameters=[params_file],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'prior_pcd_file', default_value='',
            description='先验点云路径，空值使用 map_dir 下的 map.pcd。',
        ),
        DeclareLaunchArgument(
            'map_dir', default_value='',
            description='地图目录，空值使用 $ROS_HOME/agx_3dnav_bringup/maps。',
        ),
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='重定位参数文件，空值使用 global_relocalization_kiss_matcher 的默认配置。',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
