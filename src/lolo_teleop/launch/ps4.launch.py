"""PS4 intent node (Step 08 Phase 2): joy_node + joy_teleop. Nothing is sent to the robot.
  device_id:=0   (joy_node device index; js0)
  robot_ids:=a,b (multi-robot: robots the PS4 can select; empty = single robot)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def setup(context):
    ids = [r.strip().strip('/') for r in
           LaunchConfiguration('robot_ids').perform(context).split(',') if r.strip()]
    config = PathJoinSubstitution([FindPackageShare('lolo_teleop'), 'config', 'ps4_mapping.yaml'])
    device = ParameterValue(LaunchConfiguration('device_id'), value_type=int)
    return [
        Node(package='joy', executable='joy_node', name='joy_node', output='screen',
             parameters=[{'device_id': device, 'deadzone': 0.0, 'autorepeat_rate': 20.0}]),
        Node(package='lolo_teleop', executable='joy_teleop', name='joy_teleop',
             output='screen', parameters=[config] + ([{'robot_ids': ids}] if ids else [])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device_id', default_value='0'),
        DeclareLaunchArgument('robot_ids', default_value=''),
        OpaqueFunction(function=setup),
    ])
