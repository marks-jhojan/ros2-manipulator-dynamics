from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='drone_surveillance',
            executable='drone_publisher',
            name='drone_publisher',
            namespace='dron1',
            output='screen'
        ),
        Node(
            package='drone_surveillance',
            executable='surveillance_subscriber',
            name='surveillance_subscriber',
            namespace='dron1',
            output='screen'

        ),
        Node(
            package='drone_surveillance',
            executable='drone_service',
            name='drone_service',
            namespace='dron1',
            output='screen'
	),
        Node(
            package='rqt_graph',
            executable='rqt_graph',
            namespace='rqt_graph',
        )

    ])


