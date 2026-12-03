"""Nav2（无 AMCL）+ 静态地图 + 生命周期 gate + RViz + 可选底盘速度桥。

Nav2 以 autostart=false 启动，等全局
重定位给出有效位姿后，由 localization_nav2_gate 通过
/lifecycle_manager_navigation/manage_nodes 拉起；定位丢失时再次暂停。
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot_config import (  # noqa: E402
    as_bool,
    declare_robot_arguments,
    map_file,
    robot_profile,
    share_path,
    value_or,
)


def _launch_setup(context, *args, **kwargs):
    profile = robot_profile(context)
    use_sim_time = as_bool(LaunchConfiguration('use_sim_time').perform(context))
    autostart = LaunchConfiguration('autostart').perform(context)
    map_topic = value_or(LaunchConfiguration('map_topic').perform(context), '/nav_map')

    params_file = profile['nav2_params_file']
    if profile['footprint']:
        # robot_config 的车体轮廓覆盖参数文件里所有 footprint（局部与全局代价地图）。
        params_file = RewrittenYaml(
            source_file=params_file,
            param_rewrites={'footprint': profile['footprint']},
            convert_types=False,
        ).perform(context)
    map_yaml_file = map_file(context, 'map', 'map.yaml')
    if not os.path.isfile(map_yaml_file):
        raise RuntimeError(f'地图文件不存在：{map_yaml_file}（先建图并运行 scripts/save_map.sh，'
                           '或用 map_dir:= / map:= 指定）')

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
        # 导航话题与 TF 是全局的；显式给空 namespace，避免外层同名 launch 参数传进来。
        launch_arguments={
            'namespace': '',
            'params_file': params_file,
            'use_sim_time': str(use_sim_time).lower(),
            'autostart': 'false',
        }.items(),
    )

    actions = [
        navigation,
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            remappings=[('/map', map_topic)],
            parameters=[params_file, {'yaml_filename': map_yaml_file, 'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': True},
                {'node_names': ['map_server']},
            ],
        ),
    ]

    if as_bool(LaunchConfiguration('localization_gate').perform(context)):
        actions.append(
            Node(
                package='agx_3dnav_bringup',
                executable='localization_nav2_gate.py',
                name='localization_nav2_gate',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'valid_debounce_sec': 1.5,
                    'invalid_debounce_sec': 2.0,
                    'minimum_transition_interval_sec': 5.0,
                }],
            )
        )
    else:
        actions.append(
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[
                    {'use_sim_time': use_sim_time},
                    {'autostart': autostart == 'true'},
                    {'node_names': [
                        'controller_server', 'smoother_server', 'planner_server',
                        'behavior_server', 'bt_navigator', 'waypoint_follower',
                        'velocity_smoother',
                    ]},
                ],
            )
        )

    # 底盘不直接订阅 /cmd_vel 时，由 cmd_vel_bridge 限幅后转发到 cmd_vel_topic。
    if profile['cmd_vel_topic'].strip('/') not in ('', 'cmd_vel'):
        actions.append(
            Node(
                package='agx_3dnav_bringup',
                executable='cmd_vel_bridge.py',
                name='cmd_vel_bridge',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'input_topic': 'cmd_vel',
                    'output_topic': profile['cmd_vel_topic'],
                    'max_linear': float(profile['max_linear_velocity']),
                    'max_angular': float(profile['max_angular_velocity']),
                }],
            )
        )

    if as_bool(LaunchConfiguration('rviz').perform(context)):
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', share_path('rviz', 'nav2.rviz')],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='无 gate 时是否自动启动 Nav2。'),
        DeclareLaunchArgument('localization_gate', default_value='true',
                              description='用重定位状态控制 Nav2 生命周期。'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value='',
                              description='地图 yaml，空值使用 map_dir 下的 map.yaml。'),
        DeclareLaunchArgument('map_dir', default_value='',
                              description='地图目录，空值使用 $ROS_HOME/agx_3dnav_bringup/maps。'),
        DeclareLaunchArgument('map_topic', default_value='/nav_map',
                              description='map_server 发布的地图话题。'),
        *declare_robot_arguments(),
        OpaqueFunction(function=_launch_setup),
    ])
