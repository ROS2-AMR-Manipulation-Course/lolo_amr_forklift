"""AMCL localization in a saved map (Step 11): map_server + amcl + lifecycle manager.

  map:=<file.yaml>           default lolo_slam/maps/warehouse_dev_sim.yaml (dev world, simulated)
  initial_x:=0 initial_y:=0 initial_yaw:=0   starting pose IN THE MAP FRAME. The saved maps use the
                             spawn pose (-9.75, -6.75, yaw 0 in the world) as origin, so a robot at the
                             default spawn is at 0, 0, 0
  use_sim_time:=true|false   (default true)
  robot_id:=lolo_01          multi-robot: namespace /lolo_01, frames lolo_01/map, lolo_01/odom,
                             lolo_01/base_footprint, TF on /lolo_01/tf. Empty = single robot, plain names
  rviz:=true|false           start RViz (config/localization.rviz, default true; false when headless)

Needs a running robot with sensors:=light (or full) and odom -> base_footprint (ekf:=true).
Do NOT start lolo_slam at the same time: both publish map -> odom.
Set a new pose in RViz with the "2D Pose Estimate" tool, or: ros2 service call
/reinitialize_global_localization std_srvs/srv/Empty  (spread particles over the whole map).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    share = get_package_share_directory('lolo_localization')
    robot_id = LaunchConfiguration('robot_id').perform(context).strip('/')
    prefix = f'{robot_id}/' if robot_id else ''
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    cfg = os.path.join(share, 'config', 'amcl.yaml')
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    def f(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    amcl_params = [cfg, {'use_sim_time': sim,
                         'initial_pose.x': f('initial_x'), 'initial_pose.y': f('initial_y'),
                         'initial_pose.yaw': f('initial_yaw')}]
    if robot_id:
        amcl_params.append({'global_frame_id': f'{prefix}map', 'odom_frame_id': f'{prefix}odom',
                            'base_frame_id': f'{prefix}base_footprint'})
    map_params = [cfg, {'use_sim_time': sim, 'yaml_filename': LaunchConfiguration('map')}]
    if robot_id:
        map_params.append({'frame_id': f'{prefix}map'})
    nodes = [
        Node(package='nav2_map_server', executable='map_server', name='map_server', namespace=robot_id,
             output='screen', parameters=map_params, remappings=tf),
        Node(package='nav2_amcl', executable='amcl', name='amcl', namespace=robot_id,
             output='screen', parameters=amcl_params, remappings=tf),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', namespace=robot_id, output='screen',
             parameters=[{'use_sim_time': sim, 'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'config', 'localization.rviz')],
             parameters=[{'use_sim_time': sim}],
             remappings=[(t, f'/{robot_id}{t}') for t in ('/map', '/scan', '/tf', '/tf_static',
                                                       '/robot_description', '/particle_cloud',
                                                       '/amcl_pose', '/odom', '/initialpose')] if robot_id else [],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    return nodes


def generate_launch_description():
    default_map = os.path.join(get_package_share_directory('lolo_slam'), 'maps', 'warehouse_dev_sim.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Multi-robot: namespace and frame prefix. Empty = single robot'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
