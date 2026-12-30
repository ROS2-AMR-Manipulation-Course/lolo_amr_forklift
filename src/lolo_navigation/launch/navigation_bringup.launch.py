"""LOLO bringup for navigation: localization (map_server + AMCL) + Nav2 + RViz in one command.

  controller_type:=rpp|mppi|vp
  map:=<file.yaml | name in lolo_slam/maps>   default warehouse_dev_sim.yaml
  initial_x:=, initial_y:=, initial_yaw:=     starting pose in the map frame
  localization:=true|false   false if AMCL is already running
  allow_reversing:=auto|true|false  default auto (reversing only without the route server), see navigation.launch.py
  use_route_server:=true|false default false; graph_filepath:=<file.geojson>; see navigation.launch.py
                             (the default graph fits map:=warehouse_v2_sim.yaml only)
  rviz:=true|false           default true (lolo_navigation/rviz/navigation.rviz)
  robot_id:=, use_sim_time:=, params_file:=, controller_params_file:=, autostart:=, use_composition:=,
  use_respawn:=, log_level:=

Layout follows trailobot_amr trailobot_navigation/launch/bringup.launch.py (Apache-2.0).
Does NOT start the robot or teleop. Start these first:
  lolo_gazebo robot_sim.launch.py (sensors:=light ekf:=true safety_gate:=true)
  lolo_teleop teleop.launch.py   (without teleop_mux the robot does not move)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV_ARGS = ('robot_id', 'use_sim_time', 'controller_type', 'controller', 'params_file',
            'controller_params_file', 'autostart', 'use_composition', 'use_respawn', 'log_level', 'allow_reversing',
            'use_route_server', 'graph_filepath', 'route_bt_xml')


def find_map(value):
    """Use an existing path as given, else look the name up in lolo_slam/maps."""
    if os.path.isfile(value):
        return os.path.abspath(value)
    candidate = os.path.join(get_package_share_directory('lolo_slam'), 'maps', value)
    if os.path.isfile(candidate):
        return candidate
    raise RuntimeError(f"map '{value}' not found (also tried {candidate})")


def include(package, launch_file, arguments):
    # forwarding=False: the included file sees only `arguments`, so empty bringup values do not hide its
    # defaults, and its rviz:=false does not leak out.
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                                 launch_arguments=arguments.items())], forwarding=False)


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    actions = []
    if value('localization').lower() == 'true':
        actions.append(include('lolo_localization', 'localization.launch.py', {
            'map': find_map(value('map')), 'rviz': 'false',
            **{n: value(n) for n in ('robot_id', 'use_sim_time', 'initial_x', 'initial_y', 'initial_yaw')}}))
    # Empty values are left out so navigation.launch.py applies its own defaults.
    actions.append(include('lolo_navigation', 'navigation.launch.py',
                           {'rviz': 'false', **{n: value(n) for n in NAV_ARGS if value(n)}}))
    actions.append(Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', os.path.join(get_package_share_directory('lolo_navigation'), 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': value('use_sim_time').lower() == 'true'}],
        condition=IfCondition(LaunchConfiguration('rviz'))))
    return actions


def generate_launch_description():
    defaults = {
        'robot_id': '', 'use_sim_time': 'true', 'map': 'warehouse_dev_sim.yaml',
        'initial_x': '0.0', 'initial_y': '0.0', 'initial_yaw': '0.0',
        'localization': 'true', 'rviz': 'true',
        'controller_type': '', 'controller': '', 'params_file': '', 'controller_params_file': '',
        'autostart': 'true', 'use_composition': 'False', 'use_respawn': 'False', 'log_level': 'info',
        'allow_reversing': 'auto', 'use_route_server': 'false', 'graph_filepath': '', 'route_bt_xml': '',
    }
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=v) for n, v in defaults.items()]
        + [OpaqueFunction(function=setup)])
