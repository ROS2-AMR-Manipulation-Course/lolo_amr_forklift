"""slam_toolbox online async mapping for LOLO (Step 10).

  use_sim_time:=true|false   (default true: Gazebo)
  robot_id:=lolo_01          multi-robot: node namespace /lolo_01, frames lolo_01/map, lolo_01/odom,
                             lolo_01/base_footprint, scan /lolo_01/scan, map /lolo_01/map, TF on
                             /lolo_01/tf. Empty (default) = single robot, plain names.
  params_file:=<path>        default config/mapping.yaml
  rviz:=true|false           start RViz with config/slam.rviz (default true; use false when headless)
                             With robot_id the topics are remapped to /<robot_id>/..., but the
                             Fixed Frame stays 'map': set it to <robot_id>/map in RViz by hand.

Needs a running robot with sensors:=light or full and odom -> base_footprint (ekf:=true).
The node is a lifecycle node: this launch configures and activates it.
Save a map: see docs/07_SLAM.md section 6.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def setup(context):
    robot_id = LaunchConfiguration('robot_id').perform(context).strip('/')
    prefix = f'{robot_id}/' if robot_id else ''
    params = [LaunchConfiguration('params_file'),
              {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]
    if robot_id:
        params.append({'map_frame': f'{prefix}map', 'odom_frame': f'{prefix}odom',
                       'base_frame': f'{prefix}base_footprint'})
    slam = LifecycleNode(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        namespace=robot_id, output='screen', parameters=params,
        # slam_toolbox publishes /map and /map_metadata with absolute names: pull them into the namespace
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('/map', 'map'), ('/map_metadata', 'map_metadata')])
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam), transition_id=Transition.TRANSITION_CONFIGURE))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam), transition_id=Transition.TRANSITION_ACTIVATE))]))
    ns = f'/{robot_id}' if robot_id else ''
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', os.path.join(get_package_share_directory('lolo_slam'), 'config', 'slam.rviz')],
        parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
        remappings=[(t, f'{ns}{t}') for t in ('/map', '/scan', '/tf', '/tf_static', '/robot_description')]
        if robot_id else [],
        condition=IfCondition(LaunchConfiguration('rviz')))
    return [slam, activate, configure, rviz]


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('lolo_slam'), 'config', 'mapping.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Multi-robot: namespace and frame prefix. Empty = single robot'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
