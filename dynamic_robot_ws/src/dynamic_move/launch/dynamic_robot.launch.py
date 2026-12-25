from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """
    Inicia la arquitectura completa para la simulación
    dinámica del manipulador UR5e reducido a 4 GDL.
    """

    orbit_weaver_node = Node(
        package='dynamic_move',
        executable='orbit_weaver',
        name='orbit_weaver',
        output='screen'
    )

    motion_foundry_node = Node(
        package='dynamic_move',
        executable='motion_foundry',
        name='motion_foundry',
        output='screen'
    )

    torque_forge_node = Node(
        package='dynamic_move',
        executable='torque_forge',
        name='torque_forge',
        output='screen'
    )

    state_cartographer_node = Node(
        package='dynamic_move',
        executable='state_cartographer',
        name='state_cartographer',
        output='screen'
    )

    spatial_tracer_node = Node(
        package='dynamic_move',
        executable='spatial_tracer',
        name='spatial_tracer',
        output='screen'
    )

    response_observer_node = Node(
        package='dynamic_move',
        executable='response_observer',
        name='response_observer',
        output='screen'
    )

    return LaunchDescription(
        [
            orbit_weaver_node,
            motion_foundry_node,
            torque_forge_node,
            state_cartographer_node,
            spatial_tracer_node,
            response_observer_node,
        ]
    )
