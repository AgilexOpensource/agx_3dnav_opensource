"""Shared helpers for the agx_3dnav_bringup launch files.

机器人相关的默认值集中在 config/robot.yaml（可用 robot_config:= 换一份），
每一项都可以用同名 launch 参数覆盖。导航自己的坐标系名固定，不随机器人变化。
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

PACKAGE_NAME = 'agx_3dnav_bringup'

NAV_FRAMES = {
    'map_frame': 'map',
    'odom_frame': 'odom',
    'base_footprint_frame': 'base_footprint',
    'base_link_frame': 'base_link',
    'lidar_frame': 'livox_frame',
}

ROBOT_ARGUMENTS = {
    'robot_config': '机器人适配参数文件，空值使用本包 config/robot.yaml。',
    'base_link_height': 'base_footprint -> base_link 的 z，空值取 robot_config。',
    'lidar_x': 'base_link -> livox_frame 的 x，空值取 robot_config。',
    'lidar_y': 'base_link -> livox_frame 的 y，空值取 robot_config。',
    'lidar_z': 'base_link -> livox_frame 的 z，空值取 robot_config。',
    'livox_config': 'MID360 网络配置 JSON，空值取 robot_config。',
    'livox_auto_ip': '启动驱动前自动填主机与雷达 IP（true / false），空值取 robot_config。',
    'livox_interface': '连雷达的网卡名，空值取 robot_config；都为空时依次尝试本机网卡。',
    'footprint': '车体轮廓 [[x, y], ...]（base_footprint 下），空值取 robot_config。',
    'nav2_params_file': 'Nav2 参数文件，空值取 robot_config。',
    'cmd_vel_topic': '底盘速度话题，空值取 robot_config；最终为空则不启动速度转发。',
    'max_linear_velocity': 'cmd_vel_bridge 线速度上限，空值取 robot_config。',
    'max_angular_velocity': 'cmd_vel_bridge 角速度上限，空值取 robot_config。',
}


def share_path(*parts):
    return os.path.join(get_package_share_directory(PACKAGE_NAME), *parts)


def runtime_path(*parts):
    """$ROS_HOME（默认 ~/.ros）/agx_3dnav_bringup 下的路径，存放运行时生成的文件。"""
    ros_home = os.environ.get('ROS_HOME') or os.path.join(os.path.expanduser('~'), '.ros')
    return os.path.join(ros_home, PACKAGE_NAME, *parts)


def map_file(context, argument, name):
    """argument 非空时直接用；否则取 map_dir（空值为 runtime_path('maps')）下的 name。"""
    path = LaunchConfiguration(argument).perform(context).strip()
    if path:
        return os.path.abspath(os.path.expanduser(path))
    map_dir = LaunchConfiguration('map_dir').perform(context).strip() or runtime_path('maps')
    return os.path.join(os.path.abspath(os.path.expanduser(map_dir)), name)


def declare_robot_arguments():
    return [
        DeclareLaunchArgument(name, default_value='', description=description)
        for name, description in ROBOT_ARGUMENTS.items()
    ]


def forward_robot_arguments(context):
    """把机器人参数原样传给被 include 的本包 launch。"""
    return {name: LaunchConfiguration(name).perform(context) for name in ROBOT_ARGUMENTS}


def robot_profile(context):
    """读取 robot_config，再用非空的 launch 参数逐项覆盖。"""
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    config_file = arg('robot_config') or share_path('config', 'robot.yaml')
    if not os.path.isfile(config_file):
        raise RuntimeError(f'robot_config 不存在：{config_file}')
    with open(config_file, encoding='utf-8') as stream:
        config = yaml.safe_load(stream) or {}

    lidar_xyz = list(config.get('lidar_xyz', [0.0, 0.0, 0.0]))
    for index, axis in enumerate('xyz'):
        if arg(f'lidar_{axis}'):
            lidar_xyz[index] = arg(f'lidar_{axis}')

    config_dir = os.path.dirname(os.path.abspath(config_file))
    livox_config = arg('livox_config') or str(config.get('livox_config') or '')
    if livox_config and not os.path.isabs(livox_config):
        livox_config = os.path.join(config_dir, livox_config)

    # 相对路径先找 robot_config 所在目录（命令行给的找当前目录），再找本包 config/。
    nav2_params_file = arg('nav2_params_file')
    nav2_base = os.getcwd() if nav2_params_file else config_dir
    nav2_params_file = resolve_file(
        nav2_params_file or str(config.get('nav2_params_file') or 'nav2_diff.yaml'), nav2_base)

    footprint = yaml.safe_load(arg('footprint')) if arg('footprint') else config.get('footprint')

    profile = {
        'base_link_height': float(arg('base_link_height') or config.get('base_link_height', 0.0)),
        'lidar_xyz': [float(value) for value in lidar_xyz],
        'livox_config': livox_config,
        'livox_auto_ip': as_bool(arg('livox_auto_ip') or config.get('livox_auto_ip', True)),
        'livox_interface': arg('livox_interface') or str(config.get('livox_interface') or ''),
        'footprint': format_footprint(footprint),
        'nav2_params_file': nav2_params_file,
        'cmd_vel_topic': arg('cmd_vel_topic') or str(config.get('cmd_vel_topic') or ''),
        'max_linear_velocity': float(
            arg('max_linear_velocity') or config.get('max_linear_velocity', 0.3)),
        'max_angular_velocity': float(
            arg('max_angular_velocity') or config.get('max_angular_velocity', 1.0)),
    }
    profile.update(NAV_FRAMES)
    return profile


def resolve_file(path, base_dir):
    if os.path.isabs(path):
        return path
    for candidate in (os.path.join(base_dir, path), share_path('config', path)):
        if os.path.isfile(candidate):
            return candidate
    raise RuntimeError(f'找不到文件：{path}（已查 {base_dir} 与 {share_path("config")}）')


def format_footprint(points):
    """[[x, y], ...] -> Nav2 costmap 的 footprint 字符串；空值返回 ''（沿用 Nav2 参数文件）。"""
    if not points:
        return ''
    if len(points) < 3 or any(len(point) != 2 for point in points):
        raise RuntimeError(f'footprint 至少需要 3 个 [x, y] 点：{points}')
    return '[' + ', '.join(f'[{float(x)}, {float(y)}]' for x, y in points) + ']'


def as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def value_or(value, fallback):
    text = str(value).strip()
    return text if text else fallback
