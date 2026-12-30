"""ArUco pallet marker detection.

  robot_id:=lolo_01        namespace /lolo_01, TF on /lolo_01/tf, frames lolo_01/aruco_<id>
  use_sim_time:=true|false
  target_marker_id:=0      marker published on aruco_dock_pose (-1 = none)

Needs the fork camera: in simulation start robot_sim.launch.py with sensors:=vision (or full).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    rid = value('robot_id').strip('/')
    config = os.path.join(get_package_share_directory('lolo_perception'), 'config', 'aruco.yaml')
    return [Node(
        package='lolo_perception', executable='aruco_node', name='aruco_node', namespace=rid, output='screen',
        parameters=[config, {'use_sim_time': value('use_sim_time').lower() == 'true',
                             'target_marker_id': int(value('target_marker_id')),
                             'tf_frame_prefix': f'{rid}/' if rid else ''}],
        remappings=[('/tf', f'/{rid}/tf' if rid else '/tf'),
                    ('/tf_static', f'/{rid}/tf_static' if rid else '/tf_static')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('target_marker_id', default_value='-1'),
        OpaqueFunction(function=setup),
    ])
