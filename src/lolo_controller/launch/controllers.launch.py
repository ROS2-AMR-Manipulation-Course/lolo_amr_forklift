"""Start the LOLO controllers in an already running controller_manager."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    robot_id = LaunchConfiguration('robot_id')
    # One spawner activates the controllers in this order
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Multi-robot: namespace of the controller manager. '
                                          'Empty = /controller_manager (single robot)'),
        Node(
            package='controller_manager', executable='spawner', namespace=robot_id,
            arguments=['joint_state_broadcaster', 'tricycle_controller', 'fork_controller',
                       '--controller-manager', PythonExpression(
                           ["'/' + '", robot_id, "' + '/controller_manager' if '", robot_id,
                            "' else '/controller_manager'"]),
                       '--controller-manager-timeout', '120'],
            output='screen'),
    ])
