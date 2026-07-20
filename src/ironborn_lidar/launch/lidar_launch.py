import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_share = get_package_share_directory('ironborn_lidar')
    config_file = os.path.join(pkg_share, 'config', 'lidar_config.yaml')

    scan_topic = LaunchConfiguration('scan_topic')
    parkur_modu = LaunchConfiguration('parkur_modu')
    cost_map_kayit = LaunchConfiguration('cost_map_kayit')

    return LaunchDescription([
        DeclareLaunchArgument('scan_topic', default_value='/ironborn/lidar/scan', description='Lidar scan topic'),
        DeclareLaunchArgument('parkur_modu', default_value='1', description='Parkur mode (1, 2, or 3)'),
        DeclareLaunchArgument('cost_map_kayit', default_value='true', description='Enable cost map CSV recording'),

        Node(
            package='ironborn_lidar',
            executable='lidar_okuyucu',
            name='lidar_okuyucu_node',
            output='screen',
            parameters=[
                config_file,
                {
                    'scan_topic': scan_topic,
                    'parkur_modu': parkur_modu,
                    'cost_map_kayit': cost_map_kayit
                }
            ]
        )
    ])
