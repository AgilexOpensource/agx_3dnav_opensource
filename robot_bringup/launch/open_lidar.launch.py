from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include_package_launch(
    package_name,
    launch_file,
    launch_directory="launch",
):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare(package_name),
                launch_directory,
                launch_file,
            ])
        )
    )


def generate_launch_description():
    livox_delay = LaunchConfiguration("livox_delay")

    livox_driver = include_package_launch(
        "livox_ros_driver2",
        "rviz_MID360s_launch.py",
        launch_directory="launch_ROS2",
    )

    return LaunchDescription([
        DeclareLaunchArgument("livox_delay", default_value="1.0"),
        TimerAction(period=livox_delay, actions=[livox_driver]),
    ])
