from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    robot_name = LaunchConfiguration('robot_name')
    motion_mode = LaunchConfiguration('motion_mode')

    q1_deg = LaunchConfiguration('q1_deg')
    q2_deg = LaunchConfiguration('q2_deg')

    q1_amplitude_deg = LaunchConfiguration('q1_amplitude_deg')
    q2_amplitude_deg = LaunchConfiguration('q2_amplitude_deg')

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name',
            default_value='UR10_reducido_2R'
        ),

        DeclareLaunchArgument(
            'motion_mode',
            default_value='fixed'
        ),

        DeclareLaunchArgument(
            'q1_deg',
            default_value='30.0'
        ),

        DeclareLaunchArgument(
            'q2_deg',
            default_value='45.0'
        ),

        DeclareLaunchArgument(
            'q1_amplitude_deg',
            default_value='70.0'
        ),

        DeclareLaunchArgument(
            'q2_amplitude_deg',
            default_value='60.0'
        ),

        Node(
            package='kinematic_robot',
            executable='ur10_fk_publisher',
            name='ur10_fk_publisher',
            output='screen',
            parameters=[{
                'robot_name': robot_name,

                'base_height': 0.1273,
                'l1': 0.612,
                'l2': 0.5723,

                'motion_mode': motion_mode,

                'q1_deg': ParameterValue(q1_deg, value_type=float),
                'q2_deg': ParameterValue(q2_deg, value_type=float),

                'q1_amplitude_deg': ParameterValue(q1_amplitude_deg, value_type=float),
                'q2_amplitude_deg': ParameterValue(q2_amplitude_deg, value_type=float),

                'timer_period': 0.1,
            }]
        ),

        Node(
            package='kinematic_robot',
            executable='ur10_fk_calculator',
            name='ur10_fk_calculator',
            output='screen'
        ),

        Node(
            package='kinematic_robot',
            executable='ur10_fk_plotter',
            name='ur10_fk_plotter',
            output='screen'
        ),
    ])