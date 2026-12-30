"""MOCK hardware (Step 07 Phase 1): controllers without Gazebo.

Runs ros2_control_node with mock_components/GenericSystem, so commands are
echoed to states. It tests controller configuration and start-up only. It is NOT
a simulation of the robot and says nothing about real hardware.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = FindPackageShare('lolo_description')
    controller_share = FindPackageShare('lolo_controller')
    common = PathJoinSubstitution([controller_share, 'config', 'controllers.yaml'])
    overlay = PathJoinSubstitution([controller_share, 'config', 'controllers_mock.yaml'])

    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([description_share, 'urdf', 'lolo.urdf.xacro']),
        ' use_sim:=true hardware:=mock',
    ]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'estop_test', default_value='false',
            description='TEST ONLY: also start a controller that can set the MOCK '
                        'emergency-stop state'),
        LogInfo(msg='MOCK hardware: no physics, states follow commands. Not real hardware.'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[{'robot_description': robot_description}, common, overlay],
             output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'tricycle_controller', 'fork_controller',
                        '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '60'],
             output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['estop_test_controller', '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '60'],
             condition=IfCondition(LaunchConfiguration('estop_test')), output='screen'),
    ])
