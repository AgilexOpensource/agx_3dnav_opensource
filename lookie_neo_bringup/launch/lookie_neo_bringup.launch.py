from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lookie_neo_base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("lookie_neo_base"),
                "launch",
                "lookie_neo_base.launch.py",
            ])
        )
    )

    robot_tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("lookie_neo_bringup"),
                "launch",
                "robot_tf.launch.py",
            ])
        )
    )

    return LaunchDescription([
        lookie_neo_base_launch,
        robot_tf_launch,
    ])
