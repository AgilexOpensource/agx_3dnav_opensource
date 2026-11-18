import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include_package_launch(
    package_name,
    launch_file,
    launch_directory="launch",
    condition=None,
    launch_arguments=None,
):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare(package_name),
                launch_directory,
                launch_file,
            ])
        ),
        condition=condition,
        launch_arguments=(launch_arguments or {}).items(),
    )


def generate_launch_description():
    mode = LaunchConfiguration("mode")
    fast_lio_delay = LaunchConfiguration("fast_lio_delay")
    lio_interface_delay = LaunchConfiguration("lio_interface_delay")
    scan_generation_delay = LaunchConfiguration("scan_generation_delay")
    pointcloud_to_laserscan_delay = LaunchConfiguration(
        "pointcloud_to_laserscan_delay"
    )
    slam_toolbox_delay = LaunchConfiguration("slam_toolbox_delay")
    use_sim_time = LaunchConfiguration("use_sim_time")
    slam_params_file = LaunchConfiguration("slam_params_file")
    rviz_config_file = os.path.join(
        get_package_share_directory("robot_bringup"),
        "rviz",
        "slambox.rviz",
    )
    fast_lio = include_package_launch(
        "fast_lio",
        "mapping.launch.py",
        launch_arguments={"rviz": "false"},
    )

    mapping_lio_interface = include_package_launch(
        "lio_interface",
        "lio_interface_launch.py",
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mapping'"])),
    )
    nav_lio_interface = include_package_launch(
        "lio_interface",
        "fastlio_lio_interface_launch.py",
        condition=IfCondition(PythonExpression(["'", mode, "' == 'nav'"])),
    )
    sensor_scan_generation = include_package_launch(
        "sensor_scan_generation",
        "sensor_scan_generation_launch.py",
    )

    pointcloud_to_laserscan = include_package_launch(
        "lookie_neo_bringup",
        "pointcloud_to_laserscan_launch.py",
    )

    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_params_file, {"use_sim_time": use_sim_time}],
    )
    rviz2_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mapping'"])),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "mode",
            default_value="mapping",
            choices=["mapping", "nav"],
            description="Select the LIO interface launch mode.",
        ),
        DeclareLaunchArgument("fast_lio_delay", default_value="5.0"),
        DeclareLaunchArgument("lio_interface_delay", default_value="7.0"),
        DeclareLaunchArgument("scan_generation_delay", default_value="8.0"),
        DeclareLaunchArgument(
            "pointcloud_to_laserscan_delay",
            default_value="9.0",
        ),
        DeclareLaunchArgument("slam_toolbox_delay", default_value="10.0"),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock",
        ),
        DeclareLaunchArgument(
            "slam_params_file",
            default_value=os.path.join(
                get_package_share_directory("robot_bringup"),
                "config",
                "slam_toolbox_params.yaml",
            ),
            description="SLAM Toolbox parameter file",
        ),
        TimerAction(period=fast_lio_delay, actions=[fast_lio]),
        TimerAction(
            period=lio_interface_delay,
            actions=[mapping_lio_interface, nav_lio_interface],
        ),
        TimerAction(
            period=scan_generation_delay,
            actions=[sensor_scan_generation],
        ),
        TimerAction(
            period=pointcloud_to_laserscan_delay,
            actions=[pointcloud_to_laserscan],
        ),
        rviz2_node,
        TimerAction(
            period=slam_toolbox_delay,
            actions=[slam_toolbox],
            condition=IfCondition(
                PythonExpression(["'", mode, "' == 'mapping'"])
            ),
        ),
    ])
