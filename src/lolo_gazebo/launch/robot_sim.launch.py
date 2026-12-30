"""LOLO in Gazebo: world, robot_state_publisher, spawn and controllers.

Simulation only. Mass, inertia, friction and limits are estimates
(lolo_description/config). Extra arguments of gazebo.launch.py (world, gui,
run, gz_partition, ...) can also be given.

With sensors on, the Gazebo window opens only after the sensors exist, so that
"Visualize lidar" draws the rays on the robot.
"""

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler,
                            SetLaunchConfiguration, Shutdown)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def generate_launch_description():
    gazebo_share = FindPackageShare('lolo_gazebo')
    description_share = FindPackageShare('lolo_description')
    controller_share = FindPackageShare('lolo_controller')

    # Default spawn pose: the reserved home position of the warehouse worlds
    arguments = [
        DeclareLaunchArgument('x', default_value='-9.75'),
        DeclareLaunchArgument('y', default_value='-6.75'),
        DeclareLaunchArgument('z', default_value='0.002'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='false: run without the Gazebo window'),
        DeclareLaunchArgument('run', default_value='true',
                              description='false: start with the simulation paused'),
        DeclareLaunchArgument('rviz', default_value='false', description='Also start RViz'),
        DeclareLaunchArgument(
            'sensors', default_value='off', choices=['off', 'light', 'vision', 'full'],
            description='Simulated sensors: off; light = 3 LiDARs, IMU, bumper; '
                        'vision = light plus the 1280x720 colour camera; '
                        'full = light with higher LiDAR settings plus the RGB-D camera'),
        DeclareLaunchArgument(
            'lift_supervisor', default_value='false', choices=['true', 'false'],
            description='true: also start the lift supervisor (Step 07 Phase 2)'),
        DeclareLaunchArgument(
            'safety_gate', default_value='false', choices=['true', 'false'],
            description='true: motion gate of lolo_safety with a SIMULATED stop source. '
                        'The drive controller then listens only to the gate '
                        '(/lolo_safety/cmd_vel_in). Not a real emergency stop'),
        DeclareLaunchArgument(
            'ekf', default_value='false', choices=['true', 'false'],
            description='true: Step 09 local odometry EKF (lolo_localization). The drive '
                        'controller stops publishing odom -> base_footprint (overlay '
                        'controllers_sim_ekf.yaml) and the EKF publishes it and /odom'),
    ]

    # Gazebo turns package://lolo_description/... into model://lolo_description/...
    resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', PathJoinSubstitution([description_share, '..']))

    # Sensors on, window wanted and not paused: start the server alone (gui false
    # for gazebo.launch.py) and open the window later. A paused simulation does
    # not create the sensors, so it keeps the normal start
    window_later = [
        SetLaunchConfiguration('window_later', PythonExpression(
            ["'true' if '", LaunchConfiguration('gui'), "' == 'true' and '",
             LaunchConfiguration('run'), "' == 'true' and '",
             LaunchConfiguration('sensors'), "' != 'off' else 'false'"])),
        SetLaunchConfiguration('gui', PythonExpression(
            ["'false' if '", LaunchConfiguration('window_later'), "' == 'true' else '",
             LaunchConfiguration('gui'), "'"])),
    ]

    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([gazebo_share, 'launch', 'gazebo.launch.py'])))

    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([description_share, 'urdf', 'lolo.urdf.xacro']),
        ' use_sim:=true hardware:=gz',
        ' controllers_common_file:=',
        PathJoinSubstitution([controller_share, 'config', 'controllers.yaml']),
        ' controllers_file:=',
        PathJoinSubstitution([controller_share, 'config', PythonExpression(
            ["'controllers_sim_ekf.yaml' if '", LaunchConfiguration('ekf'),
             "' == 'true' else 'controllers_sim.yaml'"])]),
        ' sensor_profile:=', LaunchConfiguration('sensors'),
    ]), value_type=str)

    # Separate from the clock bridge of gazebo.launch.py. Publishes no TF
    sensor_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='lolo_sensor_bridge',
        parameters=[{'config_file': PathJoinSubstitution([
            gazebo_share, 'config',
            ['bridge_sensors_', LaunchConfiguration('sensors'), '.yaml']])}],
        condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('sensors'), "' != 'off'"])),
        output='screen')

    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-name', 'lolo', '-topic', 'robot_description',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')],
        output='screen')

    sensors_on = ["'", LaunchConfiguration('sensors'), "' != 'off'"]
    gate_off = ["'", LaunchConfiguration('safety_gate'), "' == 'false'"]
    gate_on = ["'", LaunchConfiguration('safety_gate'), "' == 'true'"]
    # With rendering sensors the simulation pauses for more than 5 s while the
    # renderer loads the meshes, and the spawner's default switch timeout expires.
    # Same controllers and order as lolo_controller/launch/controllers.launch.py
    spawner_for_sensors = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', 'tricycle_controller', 'fork_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120',
                   '--switch-timeout', '90', '--service-call-timeout', '120'],
        condition=IfCondition(PythonExpression(sensors_on + [' and '] + gate_off)),
        output='screen')

    # safety_gate:=true: the drive controller listens only to the motion gate. Long
    # time limits as for the sensor start. Same controllers and order.
    spawner_gated = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', 'tricycle_controller', 'fork_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120',
                   '--switch-timeout', '90', '--service-call-timeout', '120',
                   '--controller-ros-args',
                   '-r /tricycle_controller/cmd_vel:=/lolo_safety/cmd_vel_out'],
        condition=IfCondition(PythonExpression(gate_on)), output='screen')

    controllers = RegisterEventHandler(OnProcessExit(
        target_action=spawn,
        on_exit=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution(
                    [controller_share, 'launch', 'controllers.launch.py'])),
                condition=IfCondition(PythonExpression(
                    ["not (", *sensors_on, ") and ", *gate_off]))),
            spawner_for_sensors, spawner_gated]))

    safety_gate = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('lolo_safety'), 'launch', 'motion_gate.launch.py'])),
        launch_arguments={'estop_source': 'sim', 'use_sim_time': 'true', 'sim_estop': 'true',
                          'output_topic': '/lolo_safety/cmd_vel_out'}.items(),
        condition=IfCondition(PythonExpression(gate_on)))

    cloud_relay = Node(
        package='lolo_gazebo', executable='cloud_frame_relay.py',
        remappings=[('input', '/camera_fork/depth/points_raw'),
                    ('output', '/camera_fork/depth/points')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('sensors'), "' == 'full'"])),
        output='screen')

    # Closing the window stops the simulation, as with the normal start
    gazebo_window = ExecuteProcess(
        cmd=[PathJoinSubstitution([FindPackagePrefix('lolo_gazebo'), 'lib', 'lolo_gazebo',
                                   'open_gui_when_ready.py']),
             LaunchConfiguration('verbosity')],
        name='gazebo_window', output='screen', on_exit=Shutdown(),
        condition=IfCondition(LaunchConfiguration('window_later')))

    lift_supervisor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [controller_share, 'launch', 'lift_supervisor.launch.py'])),
        launch_arguments={'use_sim_time': 'true',
                          'safety_state_enabled': LaunchConfiguration('safety_gate')}.items(),
        condition=IfCondition(LaunchConfiguration('lift_supervisor')))

    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('lolo_localization'), 'launch', 'ekf.launch.py'])),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('ekf')))

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', PathJoinSubstitution([gazebo_share, 'config', PythonExpression(
            ["'simulation.rviz' if '", LaunchConfiguration('sensors'),
             "' == 'off' else 'sensors.rviz'"])])],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')), output='screen')

    return LaunchDescription(
        arguments + [resources] + window_later + [gazebo, gazebo_window, state_publisher,
                                                  sensor_bridge, cloud_relay, controllers,
                                                  spawn, safety_gate, lift_supervisor, ekf, rviz])
