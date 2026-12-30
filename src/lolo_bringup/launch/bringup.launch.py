"""LOLO simulation in one command: Gazebo, robot, teleop mux, localization, Nav2, perception, docking, RViz.

SIMULATION ONLY, single robot. Nothing here is a safety function.

  mode:=navigation (default)  localization + Nav2 + perception + docking
  mode:=mapping               SLAM instead; drive with teleop and save the map (docs/07_SLAM.md)

  world:=lolo_warehouse_v2.sdf (default) | lolo_warehouse_dev.sdf     gui:=true|false   gz_partition:=lolo
                              The world picks the home position, the map origin and the map (table WORLDS below):
                              v2: home (0, 0) in front of charger 1, map warehouse_v2_sim.yaml;
                              dev: home (-9.75, -6.75), the default warehouse map.
  x:= y:= yaw:=               spawn pose in the WORLD; empty = the home position of the world
  initial_x:= initial_y:= initial_yaw:=  AMCL start pose in the map; empty = calculated from the
                              spawn pose and the map origin of the world
  map:=<file.yaml>            empty = the map of the world
  navigation:=true|false      Nav2            controller_type:=rpp|mppi|vp
                              true: lolo_navigation navigation_bringup.launch.py (AMCL, Nav2, RViz)
                              false: lolo_localization only
  use_route_server:=true|false  Nav2 route server with the lane graph (default false; only with navigation and
                              the v2 world). Nav2 goals then follow the lanes (docs/08_NAVIGATION.md)
  allow_reversing:=auto|true|false  auto (default): forward only with the route server, reversing without it
  docking:=true|false         marker detection and docking server
  docking_drive:=true|false   false: docking commands go to a preview topic and the robot stays put
  task_manager:=true|false    missions (lolo_task_manager, docs/12_TASK_MANAGER.md); only with navigation AND
                              docking. Moves nothing until the load state is confirmed and a mission is sent.
                              Do not also start task_manager.launch.py
  lift_supervisor:=true|false  lift supervisor (needed for the pick below; lolo_controller)
  teleop:=true|false          teleop mux; without it the robot does not move.  ps4:=true|false
  rviz:=true|false
  startup_delay:=15           seconds between starting Gazebo and starting everything else

The robot moves only when a goal is sent. Do not run a navigation goal and a docking goal at the
same time: both write to lolo_teleop/nav/cmd_vel. Docking bypasses the Nav2 collision monitor.

Dock (in a second terminal, robot about 1.25 m before the docking point):
  ros2 run lolo_docking dock_verified.py --dock pallet_8 --marker 8 --ros-args -p use_sim_time:=true
Pick the whole pallet (dock, verify, insert, lift, pull out; stage D4b, docking_manager):
  ros2 action send_goal /dock_pallet lolo_interfaces/action/DockPallet "{dock_id: pallet_8}" --feedback
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Per world: the world pose of the map origin (= the home position, the spawn pose used while mapping) and the map
# file of lolo_slam/maps ('' = the default map of navigation_bringup.launch.py). A world not listed uses the dev entry.
WORLDS = {
    'lolo_warehouse_dev.sdf': {'origin': (-9.75, -6.75), 'map': ''},
    'lolo_warehouse_v2.sdf': {'origin': (0.0, 0.0), 'map': 'warehouse_v2_sim.yaml'},
}
FALLBACK_WORLD = 'lolo_warehouse_dev.sdf'

DEFAULTS = {
    'mode': 'navigation',
    'world': 'lolo_warehouse_v2.sdf', 'gui': 'true',
    # Must not be empty: this name reaches gazebo.launch.py, whose own default would then be skipped
    'gz_partition': os.environ.get('GZ_PARTITION') or 'lolo',
    'x': '', 'y': '', 'yaw': '0.0',
    'initial_x': '', 'initial_y': '', 'initial_yaw': '', 'map': '',
    'navigation': 'true', 'controller_type': 'rpp', 'use_route_server': 'false', 'allow_reversing': 'auto',
    'docking': 'true', 'docking_drive': 'true',
    'teleop': 'true', 'ps4': 'false', 'rviz': 'true', 'startup_delay': '15',
    'lift_supervisor': 'true', 'task_manager': 'true',
}
CHOICES = {
    'mode': ['navigation', 'mapping'], 'controller_type': ['rpp', 'mppi', 'vp'],
    **{n: ['true', 'false'] for n in ('gui', 'navigation', 'docking', 'docking_drive', 'teleop', 'ps4', 'rviz', 'lift_supervisor',
                                   'task_manager', 'use_route_server')},
}


def launch_path(package, launch_file):
    return PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory(package), 'launch', launch_file))


def include(package, launch_file, **arguments):
    """Include in its own scope: the file sees only these arguments and nothing leaks between files."""
    return GroupAction([IncludeLaunchDescription(launch_path(package, launch_file),
                                                 launch_arguments=arguments.items())], forwarding=False)


def world_map(name):
    """Full path of a map file of lolo_slam, or '' for no file."""
    return os.path.join(get_package_share_directory('lolo_slam'), 'maps', name) if name else ''


def plan(v):
    """(robot_arguments, [(package, launch_file, arguments)], rviz_file) for the given values."""
    home = WORLDS.get(v['world'], WORLDS[FALLBACK_WORLD])
    origin = home['origin']
    v = {**v, 'x': v['x'] or str(origin[0]), 'y': v['y'] or str(origin[1])}
    mapping = v['mode'] == 'mapping'
    docking = v['docking'] == 'true' and not mapping
    navigation = v['navigation'] == 'true' and not mapping

    robot = {
        'world': v['world'], 'gui': v['gui'], 'x': v['x'], 'y': v['y'], 'yaw': v['yaw'],
        # the camera is only needed for the markers
        'sensors': 'vision' if docking else 'light',
        'ekf': 'true', 'safety_gate': 'true', 'rviz': 'false',
        'gz_partition': v['gz_partition'], 'lift_supervisor': v['lift_supervisor'],
    }

    parts = []
    if v['teleop'] == 'true':
        parts.append(('lolo_teleop', 'teleop.launch.py', {'ps4': v['ps4']}))
    if mapping:
        parts.append(('lolo_slam', 'slam.launch.py', {'use_sim_time': 'true', 'rviz': v['rviz']}))
        return robot, parts, None

    start = {
        'initial_x': v['initial_x'] or f"{float(v['x']) - origin[0]:.4f}",
        'initial_y': v['initial_y'] or f"{float(v['y']) - origin[1]:.4f}",
        'initial_yaw': v['initial_yaw'] or v['yaw'],
    }
    map_file = v['map'] or world_map(home['map'])
    if map_file:
        start['map'] = map_file
    rviz_file = None
    if navigation:
        # localization, Nav2 and its RViz view together
        parts.append(('lolo_navigation', 'navigation_bringup.launch.py',
                      {'use_sim_time': 'true', 'localization': 'true', 'rviz': v['rviz'],
                       'controller_type': v['controller_type'], 'use_route_server': v['use_route_server'],
                       'allow_reversing': v['allow_reversing'],
                       **start}))
    else:
        parts.append(('lolo_localization', 'localization.launch.py',
                      {'use_sim_time': 'true', 'rviz': 'false', **start}))
        if v['rviz'] == 'true':
            rviz_file = ('lolo_localization', 'config', 'localization.rviz')
    if docking:
        parts.append(('lolo_perception', 'aruco.launch.py',
                      {'use_sim_time': 'true'}))
        parts.append(('lolo_docking', 'docking.launch.py',
                      {'use_sim_time': 'true', 'drive': v['docking_drive']}))
    if v['task_manager'] == 'true' and navigation and docking:
        parts.append(('lolo_task_manager', 'task_manager.launch.py', {'use_sim_time': 'true'}))
    return robot, parts, rviz_file


def setup(context):
    # Read everything first: the robot include below changes some of these names (gui, rviz).
    values = {name: LaunchConfiguration(name).perform(context) for name in DEFAULTS}
    robot, parts, rviz_file = plan(values)

    later = [include(package, launch_file, **arguments) for package, launch_file, arguments in parts]
    if rviz_file:
        package, folder, name = rviz_file
        later.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                          arguments=['-d', os.path.join(get_package_share_directory(package), folder, name)],
                          parameters=[{'use_sim_time': True}]))
    return [
        # Not scoped: robot_sim.launch.py reads its arguments again later, when the controllers start.
        IncludeLaunchDescription(launch_path('lolo_gazebo', 'robot_sim.launch.py'),
                                 launch_arguments=robot.items()),
        TimerAction(period=float(values['startup_delay']), actions=later),
    ]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value, choices=CHOICES.get(name))
         for name, value in DEFAULTS.items()]
        + [OpaqueFunction(function=setup)])
