"""Several LOLO robots in one Gazebo world, each with teleop mux, localization, Nav2, markers, docking and
task manager.

SIMULATION ONLY. Nothing here is a safety function. The robots do not coordinate with each
other: there is no traffic management and no sharing of tasks between robots.

  ros2 launch lolo_bringup multi_robot_bringup.launch.py
  ros2 launch lolo_bringup multi_robot_bringup.launch.py navigation:=false   # simulation and mux only

  robots_file:=   a file name in lolo_bringup/config (default robots_v2.yaml), or a path
  world:=  safety_gate:=  ekf:=  lift_supervisor:=
  sensors:=off|light|vision|full   empty = vision with docking (fork camera), else light
  teleop:=true|false       one teleop mux per robot (Nav2 drives through it). Do not also start
                           teleop.launch.py. Keyboards are still started by hand
  nav_timeout:=            mux timeout for Nav2 commands, wall seconds. Empty = the single-robot value
                           (config/teleop.yaml, 0.3 s). The slow simulation can pause longer than that
  navigation:=true|false   AMCL + Nav2 per robot (needs sensors, ekf and teleop)
  map:=<file.yaml | name in lolo_slam/maps>   one map file, loaded by every robot
  controller_type:=rpp|mppi|vp    rviz:=true|false (one window per robot)
  use_route_server:=true|false  one route server per robot on the same lane graph (default false). The robots
                           do not reserve lanes: two can meet head-on in a two-way aisle
  allow_reversing:=auto|true|false  auto (default): forward only with the route server, reversing without it
  docking:=true|false      ArUco detector, docking servers, dock_pallet and charge_dock per robot (needs
                           navigation and lift_supervisor). Robots do not reserve docks: never send two to
                           the same dock. Docking bypasses the Nav2 collision monitor
  docking_drive:=true|false  false: docking commands go to a preview topic and the robot stays put
  task_manager:=true|false  one mission queue per robot (/<robot>/task_manager/..., docs/12_TASK_MANAGER.md);
                           only with docking. You choose the robot of each mission
  nav_delay:=60  nav_gap:=10      seconds before the first robot's Nav2 starts, then between robots

The AMCL start pose of each robot is its spawn pose, which is right only while the map frame
equals the world frame (true for the warehouse v2 map).

Other arguments of lolo_gazebo multi_robot_sim.launch.py (gui, spawn_delay, spawn_gap, ...)
can also be given.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            GroupAction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_DEFAULTS = {
    'robots_file': 'robots_v2.yaml', 'world': 'lolo_warehouse_v2.sdf', 'sensors': '',
    'safety_gate': 'true', 'ekf': 'true', 'lift_supervisor': 'true',
}
DEFAULTS = {
    **SIM_DEFAULTS, 'teleop': 'true', 'nav_timeout': '', 'navigation': 'true', 'map': 'warehouse_v2_sim.yaml',
    'controller_type': 'rpp', 'rviz': 'true', 'docking': 'true', 'docking_drive': 'true', 'nav_delay': '60', 'nav_gap': '10',
    'use_route_server': 'false', 'task_manager': 'true', 'allow_reversing': 'auto',
}


def launch_file(package, name):
    return PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory(package), 'launch', name))


def include(package, name, arguments):
    """Include in its own scope, so arguments of one robot do not reach another."""
    return GroupAction([IncludeLaunchDescription(launch_file(package, name),
                                                 launch_arguments=arguments.items())], forwarding=False)


def robot_rviz_config(robot_id):
    """Copy of the single-robot Nav2 RViz view with the topics and frames of one robot."""
    source = os.path.join(get_package_share_directory('lolo_navigation'), 'rviz', 'navigation.rviz')
    with open(source) as f:
        config = yaml.safe_load(f)

    def fill(node):
        if isinstance(node, list):
            return [fill(item) for item in node]
        if not isinstance(node, dict):
            return node
        out = {}
        for key, value in node.items():
            if key == 'Value' and isinstance(value, str) and value.startswith('/'):
                out[key] = f'/{robot_id}{value}'
            elif key in ('Fixed Frame', 'Target Frame'):
                out[key] = f'{robot_id}/{value}'
            else:
                out[key] = fill(value)
        if node.get('Class') == 'rviz_default_plugins/RobotModel':
            out['TF Prefix'] = robot_id      # the URDF link names carry no prefix
        return out

    with tempfile.NamedTemporaryFile('w', suffix=f'_{robot_id}.rviz', delete=False) as f:
        yaml.safe_dump(fill(config), f)
    return f.name


def robot_navigation(robot, values):
    """AMCL, Nav2, marker detection, docking and RViz of one robot."""
    name = str(robot['name'])
    actions = [include('lolo_navigation', 'navigation_bringup.launch.py', {
        'robot_id': name, 'use_sim_time': 'true', 'map': values['map'],
        'controller_type': values['controller_type'], 'rviz': 'false',
        'use_route_server': values['use_route_server'], 'allow_reversing': values['allow_reversing'],
        'initial_x': str(robot['x']), 'initial_y': str(robot['y']),
        'initial_yaw': str(robot.get('yaw', 0.0))})]
    if values['docking'] == 'true':
        actions.append(include('lolo_perception', 'aruco.launch.py', {'robot_id': name, 'use_sim_time': 'true'}))
        actions.append(include('lolo_docking', 'docking.launch.py', {
            'robot_id': name, 'use_sim_time': 'true', 'drive': values['docking_drive']}))
        if values['task_manager'] == 'true':
            actions.append(include('lolo_task_manager', 'task_manager.launch.py', {
                'robot_id': name, 'use_sim_time': 'true'}))
    if values['rviz'] == 'true':
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2', namespace=name, output='log',
            arguments=['-d', robot_rviz_config(name)], parameters=[{'use_sim_time': True}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
    return actions


def setup(context):
    values = {name: LaunchConfiguration(name).perform(context) for name in DEFAULTS}
    # A bare file name is looked up in this package; a path is used as given
    if os.path.basename(values['robots_file']) == values['robots_file']:
        values['robots_file'] = os.path.join(
            get_package_share_directory('lolo_bringup'), 'config', values['robots_file'])
    docking = values['docking'] == 'true' and values['navigation'] == 'true'
    values['docking'] = 'true' if docking else 'false'
    values['sensors'] = values['sensors'] or ('vision' if docking else 'light')
    with open(values['robots_file']) as f:
        robots = yaml.safe_load(f)['robots']

    # Not scoped: the robots are spawned later and read these arguments then
    actions = [IncludeLaunchDescription(
        launch_file('lolo_gazebo', 'multi_robot_sim.launch.py'),
        launch_arguments={name: values[name] for name in SIM_DEFAULTS}.items())]
    if values['teleop'] == 'true':
        actions.append(include('lolo_teleop', 'teleop.launch.py', {
            'robot_ids': ','.join(str(r['name']) for r in robots), 'ps4': 'false',
            'nav_timeout': values['nav_timeout']}))
    if values['navigation'] == 'true':
        for k, robot in enumerate(robots):
            actions.append(TimerAction(
                period=float(values['nav_delay']) + float(values['nav_gap']) * k,
                actions=robot_navigation(robot, values)))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in DEFAULTS.items()]
        + [OpaqueFunction(function=setup)])
