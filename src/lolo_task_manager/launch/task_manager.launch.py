"""One task manager. use_sim_time:=true|false; robot_id:=lolo_01 puts it in that namespace (empty = single robot).

Included by lolo_bringup (bringup.launch.py, and once per robot by multi_robot_bringup.launch.py).

Needs for real tasks: the bringup (Nav2, docking_manager, charge_manager, docking servers).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('lolo_task_manager')
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robot_id', default_value=''),
        # all its topic, service and action names are relative, so the namespace selects the robot
        Node(package='lolo_task_manager', executable='task_manager', name='task_manager', output='screen',
             namespace=LaunchConfiguration('robot_id'),
             parameters=[os.path.join(share, 'config', 'task_manager.yaml'), {'use_sim_time': sim}]),
    ])
