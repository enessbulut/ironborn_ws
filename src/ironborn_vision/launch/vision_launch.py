from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ironborn_vision',
            executable='duba_tespiti',
            name='duba_tespiti_node',
            output='screen',
            parameters=[{'mode': 'sim', 'display': False}]
        ),
        Node(
            package='ironborn_vision',
            executable='iha_renk_tespiti',
            name='iha_renk_tespiti_node',
            output='screen',
            parameters=[{'mode': 'sim'}]
        ),
        Node(
            package='ironborn_vision',
            executable='hedef_angajman',
            name='hedef_angajman_node',
            output='screen',
            parameters=[{'mode': 'sim'}]
        )
    ])
