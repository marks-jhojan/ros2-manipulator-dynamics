from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='inspection_system',
            executable='camera_publisher',
            name='camera_publisher',
            namespace='inspection',
            output='screen'
        ),
        Node(
            package='inspection_system',
            executable='inspector_subscriber',
            name='inspector_subscriber',
            namespace='inspection',
            output='screen'

        ),
	Node(
            package='rqt_graph',
            executable='rqt_graph',
            namespace='rqt_graph'
        )
    ])

