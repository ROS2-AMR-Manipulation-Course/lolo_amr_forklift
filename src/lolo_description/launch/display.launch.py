"""Display the LOLO robot description in RViz (no simulation, no hardware)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('lolo_description')

    arguments = [
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='true: joint_state_publisher_gui; false: joint_state_publisher'),
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([share, 'rviz', 'display.rviz'])),
        DeclareLaunchArgument(
            'steering_preview_range', default_value='3.1416',
            description='Slider range for viewing only, +/- rad. NOT a robot limit (TBD).'),
        DeclareLaunchArgument(
            'lift_preview_travel', default_value='1.0',
            description='Slider maximum for viewing only, m per lift stage '
                        '(forks can rise twice this). NOT a robot limit (TBD).'),
        DeclareLaunchArgument(
            'independent_lift_stages', default_value='true',
            description='true: separate sliders for both lift stages; '
                        'false: carriage follows the inner mast'),
        DeclareLaunchArgument(
            'wheel_marker', default_value='true',
            description='White stripes on the drive wheel to show spin (display only)'),
        DeclareLaunchArgument(
            'chassis_alpha', default_value='1.0',
            description='Chassis opacity; 0.3 shows the drive wheel through it'),
        DeclareLaunchArgument(
            'show_sensor_markers', default_value='false',
            description='Coloured markers at the (provisional) sensor frames'),
    ]

    robot_description = ParameterValue(
        Command([
            'xacro ', PathJoinSubstitution([share, 'urdf', 'lolo.urdf.xacro']),
            ' steering_preview_range:=', LaunchConfiguration('steering_preview_range'),
            ' lift_preview_travel:=', LaunchConfiguration('lift_preview_travel'),
            ' independent_lift_stages:=', LaunchConfiguration('independent_lift_stages'),
            ' wheel_marker:=', LaunchConfiguration('wheel_marker'),
            ' chassis_alpha:=', LaunchConfiguration('chassis_alpha'),
            ' show_sensor_markers:=', LaunchConfiguration('show_sensor_markers'),
        ]),
        value_type=str)

    # Exactly one /joint_states source is started.
    nodes = [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}], output='screen'),
        Node(
            package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
            condition=IfCondition(LaunchConfiguration('gui')), output='screen'),
        Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            condition=UnlessCondition(LaunchConfiguration('gui')), output='screen'),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ]

    return LaunchDescription(arguments + nodes)
