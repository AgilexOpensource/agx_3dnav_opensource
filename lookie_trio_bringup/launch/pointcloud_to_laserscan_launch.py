import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    config_file = os.path.join(
        get_package_share_directory('lookie_trio_bringup'),
        'config',
        'Pointcloud2d_3d.yaml'
    )

    # 定义 pointcloud_to_laserscan 节点
    pc2l_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='Pointcloud2d_3d',  
        output='screen',
        parameters=[config_file],
        remappings=[
            # 使用 sensor_scan_generation 输出的同步点云。该点云与
            # odom -> base_footprint TF 使用相同时间戳，避免 slam_toolbox
            # 因原始 Livox 点云与 TF 时间错位而丢弃全部扫描。
            ('cloud_in', '/lidar_frame_pcd'),
            ('scan', '/scan')
        ]
    )

    return LaunchDescription([
        pc2l_node
    ])
