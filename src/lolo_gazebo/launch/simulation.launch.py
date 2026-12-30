"""LOLO simulation entry point: Gazebo world, clock bridge and optional RViz.

The robot is NOT spawned yet: the description has no inertial data, so Gazebo
would create an empty model. See docs/03_GAZEBO.md Part 1. Robot spawning
will be added here once that is resolved.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('lolo_gazebo')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([share, 'launch', 'gazebo.launch.py'])))

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', PathJoinSubstitution([share, 'config', 'simulation.rviz'])],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')), output='screen')

    # Arguments of gazebo.launch.py (world, gui, run, ...) can be given here too
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Also start RViz (empty until a robot exists)'),
        gazebo,
        rviz,
    ])
