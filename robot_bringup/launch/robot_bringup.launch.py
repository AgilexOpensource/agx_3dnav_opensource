import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


DEFAULT_LAUNCH_FILES = {
    "tracer": "tracer_bringup.launch.py",
    "scout": "bringup.launch.py",
}

LAUNCH_FILE_FALLBACKS = {
    ("scout", "slam_toolbox.launch.py"): "slam_box.launch.py",
    ("scout", "scout_nav2_bringup.launch.py"): "nav2_diff.launch.py",
}


def include_robot_launch(context):
    robot_type = LaunchConfiguration("robot_type").perform(context).lower()
    launch_file = LaunchConfiguration("launch_file").perform(context)

    if robot_type not in DEFAULT_LAUNCH_FILES:
        supported = ", ".join(DEFAULT_LAUNCH_FILES)
        raise RuntimeError(
            f"Unsupported robot_type '{robot_type}'. Supported values: {supported}"
        )

    package_name = f"{robot_type}_bringup"
    launch_file = launch_file or DEFAULT_LAUNCH_FILES[robot_type]
    launch_path = os.path.join(
        get_package_share_directory(package_name), "launch", launch_file
    )

    if not os.path.isfile(launch_path):
        launch_file = LAUNCH_FILE_FALLBACKS.get((robot_type, launch_file), launch_file)
        launch_path = os.path.join(
            get_package_share_directory(package_name), "launch", launch_file
        )

    if not os.path.isfile(launch_path):
        raise RuntimeError(
            f"Launch file '{launch_file}' was not found in package '{package_name}'"
        )

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_path),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_type",
                default_value="tracer",
                description="Robot platform to start: tracer or scout",
            ),
            DeclareLaunchArgument(
                "launch_file",
                default_value="",
                description=(
                    "Launch file in the selected bringup package. An empty value "
                    "uses the platform's default bringup launch file"
                ),
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the simulation clock in included launch files",
            ),
            OpaqueFunction(function=include_robot_launch),
        ]
    )
