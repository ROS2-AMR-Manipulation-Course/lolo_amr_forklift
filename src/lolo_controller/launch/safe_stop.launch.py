"""Run the safe-stop helper once (Step 07 Phase 3). Argument: sim:=true|false."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    robot_id = LaunchConfiguration('robot_id')
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='',
                              description='Multi-robot: ROS namespace. Empty = single robot'),
        DeclareLaunchArgument('sim', default_value='true',
                              description='true: simulation time (Gazebo); false: mock'),
        Node(package='lolo_controller', executable='safe_stop.py', output='screen', namespace=robot_id,
             arguments=['--sim'], condition=IfCondition(sim)),
        Node(package='lolo_controller', executable='safe_stop.py', output='screen', namespace=robot_id,
             condition=UnlessCondition(sim)),
    ])
