from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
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
    livox_delay = LaunchConfiguration("livox_delay")
    fast_lio_delay = LaunchConfiguration("fast_lio_delay")
    lio_interface_delay = LaunchConfiguration("lio_interface_delay")
    scan_generation_delay = LaunchConfiguration("scan_generation_delay")
    pointcloud_to_laserscan_delay = LaunchConfiguration(
        "pointcloud_to_laserscan_delay"
    )

    livox_driver = include_package_launch(
        "livox_ros_driver2",
        "rviz_MID360s_launch.py",
        launch_directory="launch_ROS2",
        launch_arguments={"rviz": "false"},
    )

    fast_lio = include_package_launch(
        "fast_lio",
        "mapping.launch.py",
        launch_arguments={
            "rviz": "false",
            "mapping_scan": PythonExpression(["'true' if '", mode, "' == 'nav' else 'false'"]),
            "pcd_save": PythonExpression(["'false' if '", mode, "' == 'nav' else 'config'"]),
            "imu_sensor_qos": PythonExpression(["'true' if '", mode, "' == 'nav' else 'config'"]),
            "scan_config_file": PathJoinSubstitution([
                FindPackageShare("lookie_neo_bringup"), "config", "Pointcloud2d_3d.yaml"]),
        },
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
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mapping'"])),
    )

    pointcloud_to_laserscan = include_package_launch(
        "lookie_neo_bringup",
        "pointcloud_to_laserscan_launch.py",
        condition=IfCondition(PythonExpression(["'", mode, "' == 'mapping'"])),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "mode",
            default_value="mapping",
            choices=["mapping", "nav"],
            description="Select the LIO interface launch mode.",
        ),
        DeclareLaunchArgument("livox_delay", default_value="1.0"),
        DeclareLaunchArgument("fast_lio_delay", default_value="5.0"),
        DeclareLaunchArgument("lio_interface_delay", default_value="7.0"),
        DeclareLaunchArgument("scan_generation_delay", default_value="8.0"),
        DeclareLaunchArgument(
            "pointcloud_to_laserscan_delay",
            default_value="9.0",
        ),
        TimerAction(period=livox_delay, actions=[livox_driver]),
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
    ])
