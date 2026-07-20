"""
slam_izle.launch.py — SLAM Harita İzleyici (RViz2)

Gazebo + tam_sistem.launch.py çalışırken AYRI bir terminalden açın:
  ros2 launch ironborn_vision slam_izle.launch.py

Gösterir:
  - /map            → SLAM haritası
  - /ironborn/lidar/scan → LiDAR nokta bulutu
  - TF ağacı        → map → odom → base_link → lidar_link
  - /ironborn/slam/konum → araç odometri oku (ok simgesi)
  - /slam_toolbox/graph_visualization → SLAM pose grafı
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    rviz_config = os.path.join(
        get_package_share_directory('ironborn_vision'),
        'config',
        'slam_izle.rviz',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='slam_izleyici',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([rviz_node])
