"""Local odometry fusion (Step 09, Option A): IMU covariance relay + robot_localization EKF.

The EKF publishes odom and the TF odom -> base_footprint, so the drive controller must
have enable_odom_tf false. robot_sim.launch.py ekf:=true does both (it loads
lolo_controller/config/controllers_sim_ekf.yaml). Never start this EKF while the
controller still publishes that TF (duplicate publishers).
  use_sim_time:=true|false   (default true: Gazebo)
  robot_id:=lolo_01          multi-robot (Phase 4): namespace /lolo_01, frames lolo_01/odom and
                             lolo_01/base_footprint, TF on /lolo_01/tf. Empty (default) = single
                             robot, names exactly as before (/odom, odom, base_footprint, /tf).
The EKF never publishes map -> odom.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def setup(context):
    robot_id = LaunchConfiguration('robot_id').perform(context).strip('/')
    config = PathJoinSubstitution([FindPackageShare('lolo_localization'), 'config', 'ekf.yaml'])
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    prefix = f'{robot_id}/' if robot_id else ''
    ekf_params = [config, {'use_sim_time': use_sim_time}]
    if robot_id:   # the same names as the controller odometry (spawn_robot.launch.py)
        ekf_params.append({'map_frame': f'{prefix}map', 'odom_frame': f'{prefix}odom',
                           'base_link_frame': f'{prefix}base_footprint',
                           'world_frame': f'{prefix}odom'})
    return [
        Node(package='lolo_localization', executable='imu_covariance_relay',
             name='imu_covariance_relay', namespace=robot_id, output='screen',
             parameters=[{'use_sim_time': use_sim_time}]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             namespace=robot_id, output='screen', parameters=ekf_params,
             remappings=[('odometry/filtered', 'odom'),
                         ('/tf', 'tf'), ('/tf_static', 'tf_static')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Multi-robot: namespace and frame prefix. Empty = single robot'),
        OpaqueFunction(function=setup),
    ])
