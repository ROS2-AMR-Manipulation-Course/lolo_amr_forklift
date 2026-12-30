"""Teleop mux and PS4 intent (Step 08, namespaces in Phase 4). Output goes to
<robot>/lolo_safety/cmd_vel_in only.
  ps4:=true|false     start joy_node and joy_teleop (default true)
  device_id:=0        joy_node device index (js0)
  robot_ids:=a,b      multi-robot: one teleop_mux per robot (namespace /a, /b) and ONE joy_teleop
                      that drives the robot selected with D-pad left/right. Empty (default) =
                      single robot, names exactly as before.
  nav_timeout:=1.0    seconds (wall time) the mux keeps forwarding the last navigation command.
                      Empty (default) = value of config/teleop.yaml. Raise it only for a slow
                      simulation: it also delays the stop when navigation goes silent.
The keyboard node needs an interactive terminal: run it separately, in the robot namespace,
  ros2 run lolo_teleop keyboard_teleop --ros-args -r __ns:=/lolo_01 --params-file <share>/config/teleop.yaml
(without -r __ns:=... for a single robot).
Teleop nodes use wall time on purpose (stale checks must not depend on /clock).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def setup(context):
    share = FindPackageShare('lolo_teleop')
    mux_cfg = PathJoinSubstitution([share, 'config', 'teleop.yaml'])
    ps4_cfg = PathJoinSubstitution([share, 'config', 'ps4_mapping.yaml'])
    device = ParameterValue(LaunchConfiguration('device_id'), value_type=int)
    ps4 = IfCondition(LaunchConfiguration('ps4'))
    ids = [r.strip().strip('/') for r in
           LaunchConfiguration('robot_ids').perform(context).split(',') if r.strip()]
    mux_params = [mux_cfg]
    nav_timeout = LaunchConfiguration('nav_timeout').perform(context)
    if nav_timeout:
        mux_params.append({'nav_timeout': float(nav_timeout)})
    actions = [Node(package='lolo_teleop', executable='teleop_mux', name='teleop_mux',
                    namespace=r, output='screen', parameters=mux_params) for r in (ids or [''])]
    joy_params = [ps4_cfg] + ([{'robot_ids': ids}] if ids else [])
    actions += [
        Node(package='joy', executable='joy_node', name='joy_node', output='screen',
             parameters=[{'device_id': device, 'deadzone': 0.0, 'autorepeat_rate': 20.0}],
             condition=ps4),
        Node(package='lolo_teleop', executable='joy_teleop', name='joy_teleop',
             output='screen', parameters=joy_params, condition=ps4),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device_id', default_value='0'),
        DeclareLaunchArgument('ps4', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('robot_ids', default_value='',
                              description='Multi-robot: comma-separated robot ids. Empty = single robot'),
        DeclareLaunchArgument('nav_timeout', default_value='',
                              description='Seconds; empty = config/teleop.yaml'),
        OpaqueFunction(function=setup),
    ])
