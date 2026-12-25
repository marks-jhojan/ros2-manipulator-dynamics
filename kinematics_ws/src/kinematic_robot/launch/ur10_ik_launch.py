from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    robot_name = LaunchConfiguration('robot_name')
    target_mode = LaunchConfiguration('target_mode')

    target_x = LaunchConfiguration('target_x')
    target_y = LaunchConfiguration('target_y')
    target_z = LaunchConfiguration('target_z')

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name',
            default_value='UR10_reducido_2R'
        ),

        DeclareLaunchArgument(
            'target_mode',
            default_value='fixed'
        ),

        DeclareLaunchArgument(
            'target_x',
            default_value='0.70'
        ),

        DeclareLaunchArgument(
            'target_y',
            default_value='0.20'
        ),

        DeclareLaunchArgument(
            'target_z',
            default_value='0.1273'
        ),

        Node(
            package='kinematic_robot',
            executable='ur10_ik_publisher',
            name='ur10_ik_publisher',
            output='screen',
            parameters=[{
                'robot_name': robot_name,

                'base_height': 0.1273,
                'l1': 0.612,
                'l2': 0.5723,

                'target_mode': target_mode,

                'target_x': ParameterValue(target_x, value_type=float),
                'target_y': ParameterValue(target_y, value_type=float),
                'target_z': ParameterValue(target_z, value_type=float),

                'center_x': 0.65,
                'center_y': 0.0,
                'radius': 0.25,

                'timer_period': 0.2,
            }]
        ),

        Node(
            package='kinematic_robot',
            executable='ur10_ik_calculator',
            name='ur10_ik_calculator',
            output='screen',
            parameters=[{
                'q1_min_deg': -180.0,
                'q1_max_deg': 180.0,
                'q2_min_deg': -180.0,
                'q2_max_deg': 180.0,

                'coarse_steps': 121,
                'fine_steps': 81,

                'max_allowed_error': 0.03,
            }]
        ),

        Node(
            package='kinematic_robot',
            executable='ur10_ik_plotter',
            name='ur10_ik_plotter',
            output='screen'
        ),
    ])