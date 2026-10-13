from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_type = LaunchConfiguration("robot_type")
    launch_file = PythonExpression(
        [
            "'robot1_lite_nav2.launch.py' if '",
            robot_type,
            "' == 'tracer' else 'scout_nav2_bringup.launch.py'",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_type",
                default_value="tracer",
                choices=["tracer", "scout"],
                description="Robot platform to start",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("robot_bringup"),
                            "launch",
                            "robot_bringup.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "robot_type": robot_type,
                    "launch_file": launch_file,
                }.items(),
            ),
        ]
    )
