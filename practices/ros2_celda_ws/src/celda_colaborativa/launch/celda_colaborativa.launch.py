from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='celda_colaborativa',
            executable='publicador_celda',
            name='publicador_celda',
            namespace='celda',
            output='screen'
        ),
        Node(
            package='celda_colaborativa',
            executable='paro_emergencia',
            name='paro_emergencia',
            namespace='celda',
            output='screen'
        )
    ])
