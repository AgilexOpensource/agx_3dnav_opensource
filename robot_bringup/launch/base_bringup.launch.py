from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.substitutions import FindPackageShare


BASE_LAUNCH_TARGETS = {
    "lookie_neo": ("lookie_neo_base", "lookie_neo_base.launch.py"),
    "lookie_trio": ("lookie_trio_base", "lookie_trio_base.launch.py"),
}


def include_base_launch(context):
    robot_type = LaunchConfiguration("robot_type").perform(context)

    if robot_type not in BASE_LAUNCH_TARGETS:
        entered_value = robot_type or "<empty>"
        raise RuntimeError(
            f"Invalid robot_type '{entered_value}'. Enter exactly 'lookie_neo' "
            "or 'lookie_trio', for example: robot_type:=lookie_neo"
        )

    package_name, launch_file = BASE_LAUNCH_TARGETS[robot_type]

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [
                        FindPackageShare(package_name),
                        "launch",
                        launch_file,
                    ]
                )
            )
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_type",
                default_value=EnvironmentVariable(
                    "ROBOT_TYPE",
                    default_value="",
                ),
                description=(
                    "Robot type from ROBOT_TYPE: lookie_neo or lookie_trio"
                ),
            ),
            OpaqueFunction(function=include_base_launch),
        ]
    )
