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


NAV2_LAUNCH_FILES = {
    "lookie_neo": "robot1_lite_nav2.launch.py",
    "lookie_trio": "lookie_trio_nav2_bringup.launch.py",
}


def include_nav2_launch(context):
    robot_type = LaunchConfiguration("robot_type").perform(context)

    if robot_type not in NAV2_LAUNCH_FILES:
        entered_value = robot_type or "<empty>"
        raise RuntimeError(
            f"Invalid robot_type '{entered_value}'. Enter exactly 'lookie_neo' "
            "or 'lookie_trio', for example: robot_type:=lookie_neo"
        )

    return [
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
                "launch_file": NAV2_LAUNCH_FILES[robot_type],
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [
                        FindPackageShare("global_relocalization_kiss_matcher"),
                        "launch",
                        "global_kiss_matcher_relocalization_launch.py",
                    ]
                )
            )
        ),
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
            OpaqueFunction(function=include_nav2_launch),
        ]
    )
