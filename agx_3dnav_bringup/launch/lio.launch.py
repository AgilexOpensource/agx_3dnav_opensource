"""MID360 + FAST-LIO（含 LIO 接口与可选的独立扫描节点）。

mode:=nav       进程内扫描 + LIO 接口，供全局重定位与 Nav2 使用。
mode:=mapping   进程内扫描（默认）；legacy_scan:=true 时改用 lio_interface
                + sensor_scan_generation + pointcloud_to_laserscan 生成扫描。

FAST-LIO 使用本包的 config/fastlio_mid360.yaml 与 config/scan_projector.yaml。
"""

import os
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot_config import (  # noqa: E402
    as_bool,
    declare_robot_arguments,
    forward_robot_arguments,
    robot_profile,
    runtime_path,
    share_path,
)


def _include(package, launch_file, launch_arguments=None, launch_directory='launch'):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare(package), '/', launch_directory, '/', launch_file,
        ]),
        launch_arguments=(launch_arguments or {}).items(),
    )


def _livox_driver(profile):
    """MID360 驱动；livox_auto_ip 时先生成填好主机与雷达 IP 的运行时配置再启动。"""
    template = profile['livox_config'] or os.path.join(
        get_package_share_directory('livox_ros_driver2'), 'config', 'MID360s_config.json')

    def driver(config_file):
        return _include('livox_ros_driver2', 'rviz_MID360s_launch.py',
                        {'rviz': 'false', 'user_config_path': config_file},
                        launch_directory='launch_ROS2')

    if not profile['livox_auto_ip']:
        return [driver(template)]
    runtime_config = runtime_path('livox_config.json')
    detect = ExecuteProcess(
        cmd=[os.path.join(get_package_prefix('agx_3dnav_bringup'), 'lib', 'agx_3dnav_bringup',
                          'livox_auto_ip.py'),
             template, runtime_config, profile['livox_interface']],
        name='livox_auto_ip',
        output='screen',
    )
    return [detect, RegisterEventHandler(OnProcessExit(
        target_action=detect, on_exit=[driver(runtime_config)]))]


def _launch_setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)
    legacy_scan = as_bool(LaunchConfiguration('legacy_scan').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)

    if mode not in ('nav', 'mapping'):
        raise RuntimeError(f'mode 只能是 nav 或 mapping，收到 {mode!r}')

    profile = robot_profile(context)

    # 导航必须由 FAST-LIO 进程内生成 /scan 与 odom->base_footprint，才能保证
    # 扫描与 TF 使用同一时间戳；建图默认也走这条链路。
    scan_in_process = mode == 'nav' or not legacy_scan
    with_lio_interface = mode == 'nav' or legacy_scan

    # 进程内扫描要查 base_footprint -> livox_frame，单独启动本文件时必须自带静态 TF。
    # nav.launch.py / mapping.launch.py 已先起 static_tf.launch.py，会传 static_tf:=false。
    actions = []
    if as_bool(LaunchConfiguration('static_tf').perform(context)):
        actions.append(_include(
            'agx_3dnav_bringup', 'static_tf.launch.py', forward_robot_arguments(context)))

    fast_lio = _include(
        'fast_lio',
        'mapping.launch.py',
        {
            'config_path': os.path.dirname(share_path('config', 'fastlio_mid360.yaml')),
            'config_file': 'fastlio_mid360.yaml',
            'rviz': 'false',
            'use_sim_time': use_sim_time,
            'mapping_scan': str(scan_in_process).lower(),
            'pcd_save': 'false' if mode == 'nav' else 'config',
            'imu_sensor_qos': 'true' if mode == 'nav' else 'config',
            'scan_config_file': share_path('config', 'scan_projector.yaml'),
        },
    )

    actions.extend([
        TimerAction(
            period=float(LaunchConfiguration('livox_delay').perform(context)),
            actions=_livox_driver(profile),
        ),
        TimerAction(
            period=float(LaunchConfiguration('fast_lio_delay').perform(context)),
            actions=[fast_lio],
        ),
    ])

    if with_lio_interface:
        lio_launch = (
            'fastlio_lio_interface_launch.py' if mode == 'nav' else 'lio_interface_launch.py'
        )
        actions.append(
            TimerAction(
                period=float(LaunchConfiguration('lio_interface_delay').perform(context)),
                actions=[_include('lio_interface', lio_launch)],
            )
        )

    if legacy_scan:
        actions.append(
            TimerAction(
                period=float(LaunchConfiguration('scan_generation_delay').perform(context)),
                actions=[
                    _include(
                        'sensor_scan_generation',
                        'sensor_scan_generation_launch.py',
                        {'use_fastlio_input': 'false'},
                    ),
                ],
            )
        )
        actions.append(
            TimerAction(
                period=float(LaunchConfiguration('pointcloud_to_laserscan_delay').perform(context)),
                actions=[
                    Node(
                        package='pointcloud_to_laserscan',
                        executable='pointcloud_to_laserscan_node',
                        name='Pointcloud2d_3d',
                        output='screen',
                        parameters=[share_path('config', 'scan_projector.yaml')],
                        remappings=[('cloud_in', '/lidar_frame_pcd'), ('scan', '/scan')],
                    ),
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='nav', choices=['nav', 'mapping'],
            description='nav：导航链路；mapping：建图链路。',
        ),
        DeclareLaunchArgument(
            'legacy_scan', default_value='false',
            description='建图时改用 lio_interface + sensor_scan_generation 生成扫描。',
        ),
        DeclareLaunchArgument(
            'static_tf', default_value='true',
            description='同时启动 base_footprint -> livox_frame 等静态 TF；'
                        'nav.launch.py / mapping.launch.py 已单独启动，会传 false。',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('livox_delay', default_value='1.0'),
        DeclareLaunchArgument('fast_lio_delay', default_value='5.0'),
        DeclareLaunchArgument('lio_interface_delay', default_value='7.0'),
        DeclareLaunchArgument('scan_generation_delay', default_value='8.0'),
        DeclareLaunchArgument('pointcloud_to_laserscan_delay', default_value='9.0'),
        *declare_robot_arguments(),
        OpaqueFunction(function=_launch_setup),
    ])
