from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    tracer_base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("tracer_base"),
                "launch",
                "tracer_base.launch.py",
            ])
        )
    )

    robot_tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("tracer_bringup"),
                "launch",
                "robot_tf.launch.py",
            ])
        )
    )

    return LaunchDescription([
        tracer_base_launch,
        robot_tf_launch,
    ])
