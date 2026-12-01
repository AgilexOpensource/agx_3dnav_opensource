import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    package_share = get_package_share_directory(
        "global_relocalization_kiss_matcher"
    )
    params_file = os.path.join(
        package_share, "config", "global_kiss_matcher_relocalization.yaml"
    )
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")

    node = Node(
        package="global_relocalization_kiss_matcher",
        executable="global_kiss_matcher_relocalization_exec",
        namespace="",
        output="screen",
        emulate_tty=True,
        remappings=remappings,
        parameters=[params_file, {"prior_pcd_file": prior_pcd_file}],
    )

    tf_broadcaster = Node(
        package="global_relocalization_kiss_matcher",
        executable="map_odom_tf_broadcaster",
        output="screen",
        remappings=remappings,
        parameters=[params_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument("prior_pcd_file", description="Prior point cloud map (PCD)."),
        node,
        tf_broadcaster,
    ])
