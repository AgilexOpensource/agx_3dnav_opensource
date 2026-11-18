import os.path
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_path = get_package_share_directory('fast_lio')
    default_config_path = os.path.join(package_path, 'config')
    default_rviz_config_path = os.path.join(
        package_path, 'rviz', 'fastlio.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    decalre_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='mid360.yaml',
        description='Config file'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=default_rviz_config_path,
        description='RViz config file path'
    )

    def launch_fast_lio(context):
        scan_enabled = LaunchConfiguration('mapping_scan').perform(context) == 'true'
        scan_parameters = {'scan_pipeline.enabled': scan_enabled}
        pcd_save = LaunchConfiguration('pcd_save').perform(context)
        if pcd_save != 'config':
            scan_parameters['pcd_save.pcd_save_en'] = pcd_save == 'true'
        imu_sensor_qos = LaunchConfiguration('imu_sensor_qos').perform(context)
        if imu_sensor_qos != 'config':
            scan_parameters['common.imu_sensor_qos'] = imu_sensor_qos == 'true'
        scan_config = LaunchConfiguration('scan_config_file').perform(context)
        if scan_enabled and scan_config:
            with open(scan_config, encoding='utf-8') as stream:
                scan_config_params = yaml.safe_load(stream)['Pointcloud2d_3d']['ros__parameters']
            scan_parameters.update({
                'scan_pipeline.' + key: value for key, value in scan_config_params.items()
                if key not in ('use_sim_time', 'transform_tolerance')
            })
        return [Node(
            package='fast_lio',
            executable='fastlio_mapping',
            parameters=[PathJoinSubstitution([config_path, config_file]),
                        {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
                        scan_parameters],
            output='screen'
        )]
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        condition=IfCondition(rviz_use)
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(decalre_config_file_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)
    ld.add_action(DeclareLaunchArgument('mapping_scan', default_value='false',
                  choices=['true', 'false'], description='Generate mapping scan and odometry TF in FAST-LIO'))
    ld.add_action(DeclareLaunchArgument('scan_config_file', default_value='',
                  description='Pointcloud2d_3d parameter file for the in-process scan projector'))
    ld.add_action(DeclareLaunchArgument('pcd_save', default_value='config',
                  choices=['config', 'true', 'false'],
                  description='Override map accumulation, or retain the parameter-file setting'))
    ld.add_action(DeclareLaunchArgument('imu_sensor_qos', default_value='config',
                  choices=['config', 'true', 'false'],
                  description='Use a deep sensor-data IMU queue for real-time navigation'))

    ld.add_action(OpaqueFunction(function=launch_fast_lio))
    ld.add_action(rviz_node)

    return ld
