"""One Gazebo world plus several namespaced LOLO robots (multi-robot simulation).

Robots come from config/robots.yaml (or robots_file). The world and the single shared
/clock bridge start once (gazebo.launch.py, unchanged). Robots are spawned one after
another, spawn_gap seconds apart, after spawn_delay seconds for the world to start.
Each robot is spawn_robot.launch.py; safety_gate, lift_supervisor and ekf are passed to every robot.
Teleop is started separately (lolo_teleop teleop.launch.py robot_ids:=a,b). Extra arguments of gazebo.launch.py (world, gui, run,
gz_partition, verbosity) can be given.
"""
import yaml
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def spawn_all(context):
    with open(LaunchConfiguration('robots_file').perform(context)) as f:
        robots = yaml.safe_load(f)['robots']
    names = [r['name'] for r in robots]
    if len(set(names)) != len(names):
        raise RuntimeError(f'duplicate robot names in robots file: {names}')
    delay = float(LaunchConfiguration('spawn_delay').perform(context))
    gap = float(LaunchConfiguration('spawn_gap').perform(context))
    spawn_file = PathJoinSubstitution([FindPackageShare('lolo_gazebo'), 'launch',
                                       'spawn_robot.launch.py'])
    actions = []
    for k, r in enumerate(robots):
        actions.append(TimerAction(period=delay + gap * k, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(spawn_file),
            launch_arguments={
                'robot_id': str(r['name']), 'x': str(r['x']), 'y': str(r['y']),
                'z': str(r.get('z', 0.002)), 'yaw': str(r.get('yaw', 0.0)),
                'sensors': LaunchConfiguration('sensors'),
                'safety_gate': LaunchConfiguration('safety_gate'),
                'lift_supervisor': LaunchConfiguration('lift_supervisor'),
                'ekf': LaunchConfiguration('ekf')}.items())]))
    return actions


def generate_launch_description():
    share = FindPackageShare('lolo_gazebo')
    bringup_share = FindPackageShare('lolo_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('robots_file', default_value=PathJoinSubstitution(
            [share, 'config', 'robots.yaml']), description='YAML with a top-level robots list'),
        DeclareLaunchArgument('sensors', default_value='off', choices=['off', 'light', 'vision', 'full']),
        DeclareLaunchArgument('safety_gate', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lift_supervisor', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ekf', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('spawn_delay', default_value='12.0',
                              description='Seconds to wait for the world before the first robot'),
        DeclareLaunchArgument('spawn_gap', default_value='20.0',
                              description='Seconds between robot spawns'),
        # Gazebo turns package://lolo_description/... into model://lolo_description/...
        # Must be set before gazebo.launch.py starts Gazebo
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', PathJoinSubstitution(
            [FindPackageShare('lolo_description'), '..'])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([share, 'launch', 'gazebo.launch.py']))),
        OpaqueFunction(function=spawn_all),
    ])
