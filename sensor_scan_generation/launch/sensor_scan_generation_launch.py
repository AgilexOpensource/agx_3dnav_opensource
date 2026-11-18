from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # config = os.path.join(
    #     get_package_share_directory('lio_interface'), 'config', 'static_tf.yaml')
    chassis_frame = LaunchConfiguration('chassis_frame')
    use_fastlio_input = LaunchConfiguration('use_fastlio_input')

    declare_chassis_frame_arg = DeclareLaunchArgument(
        'chassis_frame',
        default_value='base_link',
        description='Chassis frame name')

    sensor_scan_generation_node = Node(
        package='sensor_scan_generation',
        executable='sensor_scan_generation_node',
        namespace='',
        output='screen',
        emulate_tty=True,  # 开启提示颜色
        parameters=[{
            'use_sim_time': False,
            'chassis_frame': chassis_frame,
            'use_fastlio_input': ParameterValue(use_fastlio_input, value_type=bool),
        }],
    )

    return LaunchDescription([
        declare_chassis_frame_arg,
        DeclareLaunchArgument(
            'use_fastlio_input', default_value='false',
            description='Read synchronized FAST-LIO messages directly for mapping'),
        sensor_scan_generation_node,
    ])
