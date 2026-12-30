"""Spawn ONE namespaced LOLO into an already running Gazebo world (multi-robot).

robot_id is the ROS namespace, the Gazebo entity name and the TF frame prefix. It is the
only robot-specific input. Starts: robot_state_publisher (frame_prefix, /tf -> tf), the
create (spawn) node, the controller spawner for /<robot_id>/controller_manager and, with
sensors, a sensor bridge and (full) the point-cloud frame relay.

Optional per robot: safety_gate:=true (motion gate with the SIMULATED stop source, the drive
controller then listens only to /<robot_id>/lolo_safety/cmd_vel_out) and
lift_supervisor:=true, ekf:=true (lolo_localization EKF in the namespace; the controller then
uses controllers_sim_ekf.yaml and stops publishing odom -> base_footprint, the EKF publishes
<robot_id>/odom -> <robot_id>/base_footprint and <robot_id>/odom). Teleop is started separately
(lolo_teleop teleop.launch.py robot_ids:=...).
The single-robot launch robot_sim.launch.py is unchanged.

Controller YAML: the node keys of lolo_controller's files are rewritten at launch to
/**/<node> (one file serves every robot) and each robot gets odom_frame_id and
base_frame_id with its prefix. Temporary files only; nothing in lolo_controller changes.
"""
import os
import re
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory as share
import subprocess


def _tmp(data, tag):
    f = tempfile.NamedTemporaryFile('w', suffix=f'_{tag}.yaml', delete=False)
    yaml.safe_dump(data, f)
    f.close()
    return f.name


def _wild(path):
    with open(path) as f:
        return {'/**/' + k: v for k, v in yaml.safe_load(f).items()}


def bridge_config(source, robot_id, tag):
    """Copy of a bridge_sensors_*.yaml for one robot.

    Gazebo side /lolo/<x> -> /<robot_id>/<x> (matches the robot_id xacro argument).
    ROS side   /<x>       -> /<robot_id>/<x>.
    """
    with open(source) as f:
        entries = yaml.safe_load(f)
    for e in entries:
        e['ros_topic_name'] = f"/{robot_id}{e['ros_topic_name']}"
        gz = e['gz_topic_name']
        assert gz.startswith('/lolo/'), gz
        e['gz_topic_name'] = f"/{robot_id}/{gz[len('/lolo/'):]}"
    return _tmp(entries, f'{robot_id}_{tag}')


def setup(context):
    robot_id = LaunchConfiguration('robot_id').perform(context).strip('/')
    sensors = LaunchConfiguration('sensors').perform(context)
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', robot_id):
        raise RuntimeError(f"robot_id '{robot_id}' must be a valid ROS name (letters, digits, _)")
    ctl, desc, gaz = share('lolo_controller'), share('lolo_description'), share('lolo_gazebo')

    common = _tmp(_wild(os.path.join(ctl, 'config', 'controllers.yaml')), f'{robot_id}_common')
    ekf = LaunchConfiguration('ekf').perform(context) == 'true'
    sim = _wild(os.path.join(ctl, 'config', 'controllers_sim_ekf.yaml' if ekf else 'controllers_sim.yaml'))
    sim[f'/{robot_id}/tricycle_controller'] = {'ros__parameters': {
        'odom_frame_id': f'{robot_id}/odom', 'base_frame_id': f'{robot_id}/base_footprint'}}
    sim_file = _tmp(sim, f'{robot_id}_sim')

    urdf = subprocess.check_output([
        'xacro', os.path.join(desc, 'urdf', 'lolo.urdf.xacro'), 'use_sim:=true', 'hardware:=gz',
        f'controllers_common_file:={common}', f'controllers_file:={sim_file}',
        f'sensor_profile:={sensors}', f'robot_id:={robot_id}']).decode()

    tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', namespace=robot_id,
        parameters=[{'robot_description': urdf, 'frame_prefix': f'{robot_id}/',
                     'use_sim_time': True}],
        remappings=tf_remap, output='screen')
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', robot_id, '-topic', f'/{robot_id}/robot_description',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')])
    gate = LaunchConfiguration('safety_gate').perform(context) == 'true'
    # Long limits: with rendering sensors the simulation pauses for seconds while meshes load
    spawner_args = ['joint_state_broadcaster', 'tricycle_controller', 'fork_controller',
                    '--controller-manager', f'/{robot_id}/controller_manager',
                    '--controller-manager-timeout', '120', '--switch-timeout', '90',
                    '--service-call-timeout', '120']
    if gate:   # the drive controller listens only to the motion gate of this robot
        spawner_args += ['--controller-ros-args',
                         f'-r /{robot_id}/tricycle_controller/cmd_vel:=/{robot_id}/lolo_safety/cmd_vel_out']
    spawner = Node(package='controller_manager', executable='spawner', namespace=robot_id,
                   output='screen', arguments=spawner_args)
    actions = [state_publisher, spawn,
               RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawner]))]

    if gate:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                share('lolo_safety'), 'launch', 'motion_gate.launch.py')),
            launch_arguments={'robot_id': robot_id, 'estop_source': 'sim', 'use_sim_time': 'true',
                              'sim_estop': 'true',
                              'output_topic': 'lolo_safety/cmd_vel_out'}.items()))
    if LaunchConfiguration('lift_supervisor').perform(context) == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                ctl, 'launch', 'lift_supervisor.launch.py')),
            launch_arguments={'robot_id': robot_id, 'use_sim_time': 'true',
                              'safety_state_enabled': 'true' if gate else 'false'}.items()))
    if ekf:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                share('lolo_localization'), 'launch', 'ekf.launch.py')),
            launch_arguments={'robot_id': robot_id, 'use_sim_time': 'true'}.items()))
    if sensors != 'off':
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name=f'{robot_id}_sensor_bridge',
            parameters=[{'config_file': bridge_config(
                os.path.join(gaz, 'config', f'bridge_sensors_{sensors}.yaml'), robot_id, sensors)}],
            output='screen'))
    if sensors == 'full':
        actions.append(Node(
            package='lolo_gazebo', executable='cloud_frame_relay.py', namespace=robot_id,
            name='lolo_cloud_frame_relay',
            remappings=[('input', f'/{robot_id}/camera_fork/depth/points_raw'),
                        ('output', f'/{robot_id}/camera_fork/depth/points')],
            parameters=[{'use_sim_time': True, 'frame_id': f'{robot_id}/camera_fork_link'}],
            output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='lolo_01',
                              description='ROS namespace, Gazebo entity name and TF frame prefix'),
        DeclareLaunchArgument('x', default_value='-9.75'),
        DeclareLaunchArgument('y', default_value='-6.75'),
        DeclareLaunchArgument('z', default_value='0.002'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('sensors', default_value='off', choices=['off', 'light', 'vision', 'full']),
        DeclareLaunchArgument('safety_gate', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lift_supervisor', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ekf', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
