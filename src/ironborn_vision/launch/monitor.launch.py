"""
monitor.launch.py — İronBorn Simülasyon İzleme Araçları
Simülasyon çalışırken ayrı pencerelerde kamera + SLAM haritasını gösterir.

  Pencereler:
    1. OpenCV  : "IDA Kamera — Duba Tespiti"      (/ironborn/duba/goruntu)
    2. OpenCV  : "İHA Kamera — Renk Tespiti"      (/ironborn/camera2/image_raw)
    3. OpenCV  : "Ham Kamera"                      (/ironborn/camera/image_raw)
    4. OpenCV  : "Parkur-3 — Hedef Angajman"       (/ironborn/hedef/goruntu)
    5. RViz2   : SLAM Haritası + LiDAR + TF ağacı

Kullanım (simülasyon çalışırken ayrı terminal):
  ros2 launch ironborn_vision monitor.launch.py
  ros2 launch ironborn_vision monitor.launch.py show_hedef:=false
  ros2 launch ironborn_vision monitor.launch.py rviz:=false   # Sadece OpenCV
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # ─── Argümanlar ─────────────────────────────────────────────────────────
    show_hedef_arg = DeclareLaunchArgument(
        'show_hedef',
        default_value='true',
        description='Hedef angajman penceresini göster: true | false',
    )
    show_raw_arg = DeclareLaunchArgument(
        'show_raw',
        default_value='true',
        description='Ham kamera penceresini göster: true | false',
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='RViz2 SLAM harita penceresini aç: true | false',
    )
    scale_arg = DeclareLaunchArgument(
        'scale',
        default_value='0.85',
        description='OpenCV pencere boyut oranı (0.5–1.0)',
    )

    show_hedef = LaunchConfiguration('show_hedef')
    show_raw   = LaunchConfiguration('show_raw')
    rviz_on    = LaunchConfiguration('rviz')
    scale      = LaunchConfiguration('scale')

    # ─── RViz2 config yolu ──────────────────────────────────────────────────
    rviz_config = os.path.join(
        get_package_share_directory('ironborn_vision'),
        'config',
        'ironborn_monitor.rviz',
    )

    # ─── OpenCV Kamera Monitor Node'u ────────────────────────────────────────
    monitor_node = Node(
        package='ironborn_vision',
        executable='goruntu_monitor',
        name='goruntu_monitor',
        output='screen',
        parameters=[{
            'show_raw':   PythonExpression(["'", show_raw,   "' == 'true'"]),
            'show_hedef': PythonExpression(["'", show_hedef, "' == 'true'"]),
            'scale':      scale,
        }],
    )

    # ─── RViz2 — SLAM Haritası ───────────────────────────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_slam_monitor',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(rviz_on),
    )

    return LaunchDescription([
        show_hedef_arg,
        show_raw_arg,
        rviz_arg,
        scale_arg,
        monitor_node,
        rviz_node,
    ])
