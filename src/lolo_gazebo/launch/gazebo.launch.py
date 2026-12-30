"""Start Gazebo Harmonic with a LOLO world and bridge the simulation clock."""

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (EnvironmentVariable, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('lolo_gazebo')

    arguments = [
        DeclareLaunchArgument(
            'world',
            default_value='lolo_warehouse_dev.sdf',
            description='File name in the package worlds folder, or an absolute path '
                        '(no spaces). Full demo world: lolo_warehouse.sdf'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='false: run the Gazebo server only (no window)'),
        DeclareLaunchArgument(
            'run', default_value='true',
            description='false: start with the simulation paused'),
        DeclareLaunchArgument('verbosity', default_value='2',
                              description='Gazebo console level 0-4'),
        # ROS_DOMAIN_ID does not separate Gazebo Transport. The partition does.
        DeclareLaunchArgument(
            'gz_partition',
            default_value=EnvironmentVariable('GZ_PARTITION', default_value='lolo'),
            description='Gazebo Transport partition; use the same value for gz commands'),
    ]

    gz_args = [
        PythonExpression(["'-r ' if '", LaunchConfiguration('run'), "' == 'true' else ''"]),
        # Without a window, rendering sensors need headless (EGL) rendering
        PythonExpression(["'' if '", LaunchConfiguration('gui'),
                          "' == 'true' else '-s --headless-rendering '"]),
        '-v ', LaunchConfiguration('verbosity'), ' ',
        # An absolute 'world' path replaces the package folder in the join
        PathJoinSubstitution([share, 'worlds', LaunchConfiguration('world')]),
    ]

    environment = [
        SetEnvironmentVariable('GZ_PARTITION', LaunchConfiguration('gz_partition')),
        # Lets the worlds use model://<name> for the package models
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  PathJoinSubstitution([share, 'models'])),
    ]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='lolo_gz_bridge',
        parameters=[{'config_file': PathJoinSubstitution([share, 'config', 'bridge.yaml'])}],
        output='screen')

    return LaunchDescription(arguments + environment + [gazebo, bridge])
