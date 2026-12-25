import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import (
    ParameterValue
)


def generate_launch_description():
    package_share = get_package_share_directory(
        'dynamic'
    )

    parameter_file = os.path.join(
        package_share,
        'config',
        'dynamic_params.yaml'
    )

    simulation_mode = LaunchConfiguration(
        'simulation_mode'
    )

    simulation_mode_parameter = ParameterValue(
        simulation_mode,
        value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'simulation_mode',
            default_value='inverse',
            description=(
                'Modo de simulación: direct o inverse'
            )
        ),

        Node(
            package='dynamic',
            executable='reference_generator',
            name='reference_generator_node',
            output='screen',
            parameters=[
                parameter_file,
                {
                    'simulation_mode':
                    simulation_mode_parameter
                }
            ]
        ),

        Node(
            package='dynamic',
            executable='inverse_dynamics',
            name='inverse_dynamics_node',
            output='screen',
            parameters=[
                parameter_file,
                {
                    'simulation_mode':
                    simulation_mode_parameter
                }
            ]
        ),

        Node(
            package='dynamic',
            executable='forward_dynamics',
            name='forward_dynamics_node',
            output='screen',
            parameters=[
                parameter_file,
                {
                    'simulation_mode':
                    simulation_mode_parameter
                }
            ]
        ),

        Node(
            package='dynamic',
            executable='visualizer_3d',
            name='visualizer_3d_node',
            output='screen',
            parameters=[parameter_file]
        ),

        Node(
            package='dynamic',
            executable='plotter_node',
            name='plotter_node',
            output='screen',
            parameters=[parameter_file]
        ),
        Node(
            package='rqt_graph',
            executable='rqt_graph',
            name='rqt_graph_node',
        )
    ])