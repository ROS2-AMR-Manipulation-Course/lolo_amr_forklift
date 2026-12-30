"""Docking server for the LOLO forklift (simulation).

  drive:=false (default)   NO MOTION: commands go to lolo_docking/cmd_vel_preview, which nothing consumes.
  drive:=true              stage D2: commands go to lolo_teleop/nav/cmd_vel -> teleop_mux -> motion gate.
                           The robot REVERSES. teleop_mux must be running; manual control blocks docking
                           until lolo_teleop/resume_nav. There is no rear obstacle sensing and the collision
                           check is off. Neither the mux nor the gate is a safety function.
  manager:=true (default)  also start docking_manager: action /dock_pallet (stage D4b). It needs the lift
                           supervisor (robot_sim.launch.py lift_supervisor:=true, which lolo_bringup sets).
  charge_manager:=true (default)  also start charge_manager: action /charge_dock (docs/10_DOCKING.md 11.4)
  Both managers read config/docking_manager.yaml (time limits, heights, footprint, staging offset).
  use_sim_time:=true|false

Needs: the robot (sensors:=vision), localization, and lolo_perception aruco.launch.py target_marker_id:=<id>.
  robot_id:=lolo_01        multi-robot: namespace /lolo_01, TF on /lolo_01/tf, frames lolo_01/map, lolo_01/odom,
                           lolo_01/base_footprint. A temporary copy of the dock database gets the robot's map
                           frame. Empty = single robot. Robots do NOT reserve docks: two can be sent to one.
                           With robot_id the insertion and pull-out stop after 1.5 s (wall) without odometry
                           instead of 0.5 s, because the multi-robot simulation pauses. SIMULATION value.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# Simulated nose-first chargers 1 and 2 of lolo_warehouse_v2.sdf: the poses of charging_station_front and
# charging_station_2_front in config/dock_database.yaml
V2_CHARGER_POSES = [-0.15, 0.0, 3.14159, -0.15, -3.2, 3.14159]
MULTI_ROBOT_SIM_ODOM_TIMEOUT = 1.5    # s, wall time; simulation pauses of up to 0.93 s were measured


def robot_database(source, robot_id):
    """Path of a copy of the dock database whose docks are in <robot_id>/<frame>."""
    with open(source) as f:
        database = yaml.safe_load(f)
    for dock in database['docks'].values():
        dock['frame'] = f"{robot_id}/{dock.get('frame', 'map')}"
    with tempfile.NamedTemporaryFile('w', suffix=f'_{robot_id}_docks.yaml', delete=False) as f:
        yaml.safe_dump(database, f)
    return f.name


def setup(context):
    share = get_package_share_directory('lolo_docking')
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    command_topic = PythonExpression(["'lolo_teleop/nav/cmd_vel' if '", LaunchConfiguration('drive'),
                                      "' == 'true' else 'lolo_docking/cmd_vel_preview'"])
    robot_id = LaunchConfiguration('robot_id').perform(context).strip('/')
    database = os.path.join(share, 'config', 'dock_database.yaml')
    tf, server_frames, charger_frames, manager_overrides = [], {}, {}, {}
    if robot_id:
        if LaunchConfiguration('use_sim_time').perform(context).lower() == 'true':
            manager_overrides = {'odom_timeout': MULTI_ROBOT_SIM_ODOM_TIMEOUT}
        database = robot_database(database, robot_id)
        tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        server_frames = {'base_frame': f'{robot_id}/base_footprint', 'fixed_frame': f'{robot_id}/odom'}
        charger_frames = {'base_frame': f'{robot_id}/base_footprint', 'map_frame': f'{robot_id}/map',
                          'marker_frame': f'{robot_id}/aruco_9', 'front_poses': V2_CHARGER_POSES}
    return [
        Node(namespace=robot_id, package='opennav_docking', executable='opennav_docking', name='docking_server', output='screen',
             parameters=[os.path.join(share, 'config', 'docking_server.yaml'),
                         {'use_sim_time': sim, 'dock_database': database, **server_frames}],
             remappings=tf + [('detected_dock_pose', 'aruco_dock_pose'),
                         ('cmd_vel', command_topic)]),
        Node(namespace=robot_id, package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_docking', output='screen',
             parameters=[{'use_sim_time': sim, 'autostart': True, 'node_names': ['docking_server']}]),
        # SIMULATION ONLY: second server for the nose-first charging dock (action /dock_robot_front)
        Node(namespace=robot_id, package='opennav_docking', executable='opennav_docking', name='docking_server_front',
             output='screen', condition=IfCondition(LaunchConfiguration('use_sim_time')),
             parameters=[os.path.join(share, 'config', 'docking_server_front.yaml'),
                         {'use_sim_time': sim, 'dock_database': database, **server_frames}],
             remappings=tf + [('cmd_vel', command_topic), ('dock_robot', 'dock_robot_front'),
                         ('undock_robot', 'undock_robot_front')]),
        Node(namespace=robot_id, package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_docking_front', output='screen',
             condition=IfCondition(LaunchConfiguration('use_sim_time')),
             parameters=[{'use_sim_time': sim, 'autostart': True, 'node_names': ['docking_server_front']}]),
        # SIMULATED charging signal for charging_dock: never started without simulation time
        Node(namespace=robot_id, package='lolo_docking', executable='sim_charger.py', name='sim_charger', output='screen',
             condition=IfCondition(LaunchConfiguration('use_sim_time')), remappings=tf,
             parameters=[{'use_sim_time': sim, **charger_frames}]),
        Node(namespace=robot_id, package='lolo_docking', executable='docking_manager.py', remappings=tf, name='docking_manager', output='screen',
             condition=IfCondition(LaunchConfiguration('manager')),
             parameters=[os.path.join(share, 'config', 'docking_manager.yaml'),
                         {'use_sim_time': sim, 'dock_database': database, **manager_overrides}]),
        Node(namespace=robot_id, package='lolo_docking', executable='charge_manager.py', remappings=tf, name='charge_manager', output='screen',
             condition=IfCondition(LaunchConfiguration('charge_manager')),
             parameters=[os.path.join(share, 'config', 'docking_manager.yaml'),
                         {'use_sim_time': sim, 'dock_database': database}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('drive', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('manager', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('charge_manager', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Multi-robot: namespace and frame prefix. Empty = single robot'),
        OpaqueFunction(function=setup),
    ])
