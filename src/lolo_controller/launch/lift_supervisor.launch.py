"""Start the lift supervisor (Step 07 Phase 2). Needs fork_controller to be active."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('lolo_controller'), 'config',
                                   'lift_supervisor.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Multi-robot: ROS namespace. Empty = single robot'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true with Gazebo, false with mock'),
        DeclareLaunchArgument('estop_enabled', default_value='false',
                              description='true: read safety/estop_active (mock only for now)'),
        DeclareLaunchArgument('safety_state_enabled', default_value='false',
                              description='true: read SafetyState from lolo_safety'),
        Node(package='lolo_controller', executable='lift_supervisor.py',
             name='lift_supervisor', namespace=LaunchConfiguration('robot_id'), output='screen',
             parameters=[config, {
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                value_type=bool),
                 'estop_enabled': ParameterValue(LaunchConfiguration('estop_enabled'),
                                                 value_type=bool),
                 'safety_state_enabled': ParameterValue(
                     LaunchConfiguration('safety_state_enabled'), value_type=bool)}]),
    ])
