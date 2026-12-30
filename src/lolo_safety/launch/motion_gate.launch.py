"""Motion gate (Step 07 Phase 4). Arguments:
  estop_source:=mock|sim   (mock: mock hardware; sim: Gazebo with the SIMULATED source)
  use_sim_time:=true|false
  output_topic:=...        (default tricycle_controller/cmd_vel, relative to the namespace)
  robot_id:=lolo_01        (multi-robot: ROS namespace of the gate and the stop source; empty = single robot)
sim_estop:=true also starts the SIMULATED stop source (test only, not a real signal).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('lolo_safety'), 'config', 'motion_gate.yaml'])
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value=''),
        DeclareLaunchArgument('estop_source', default_value='mock', choices=['mock', 'sim']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('output_topic', default_value='tricycle_controller/cmd_vel'),
        DeclareLaunchArgument('sim_estop', default_value='false',
                              description='TEST ONLY: start the SIMULATED stop source'),
        Node(package='lolo_safety', executable='motion_gate', name='motion_gate',
             namespace=LaunchConfiguration('robot_id'), output='screen',
             parameters=[config, {'estop_source': LaunchConfiguration('estop_source'),
                                  'output_topic': LaunchConfiguration('output_topic'),
                                  'use_sim_time': use_sim_time}]),
        Node(package='lolo_safety', executable='sim_estop', name='sim_estop', output='screen',
             namespace=LaunchConfiguration('robot_id'),
             parameters=[{'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('sim_estop'))),
    ])
