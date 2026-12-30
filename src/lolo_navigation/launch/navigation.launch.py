"""Nav2 navigation for the LOLO tricycle (Step 12).

Template: trailobot_amr trailobot_navigation/launch/navigation.launch.py (Apache-2.0), adapted for LOLO.

  controller_type:=rpp|mppi|vp   selects config/<controller_type>_controller.yaml (controller:= also works)
  namespace:=lolo_01              namespace and frame prefix lolo_01/ (robot_id:= also works; empty = single)
  use_sim_time:=, autostart:=, params_file:=, controller_params_file:=
  allow_reversing:=auto|true|false  default auto = forward only with use_route_server:=true, reversing without it.
                                  true: planner REEDS_SHEPP, controller and velocity smoother may drive backwards.
                                  false: planner DUBIN, forward only. Both overwrite the values of the YAML files.
                                  Reversing is SIMULATION ONLY: there is no rear obstacle sensing
  use_composition:=               load the servers into one container (default false, untested)
  use_respawn:=, log_level:=
  use_route_server:=true|false    start the Nav2 route server (default false). It plans on the lane graph
                                  and navigate with behavior_trees/navigate_on_route_graph.xml, so goals follow
                                  the lanes (docking staging goals too). With a namespace, copies of the
                                  graph and the behavior tree with the frames of that robot are used.
  route_bt_xml:=<file.xml>        behavior tree used with the route server
  graph_filepath:=<file.geojson>  default config/route/warehouse_v2.geojson (fits map warehouse_v2_sim only)
  rviz:=true|false                start RViz (rviz/navigation.rviz, default false)

The map is NOT loaded here: start lolo_localization first, or use navigation_bringup.launch.py.
Command chain: controller_server -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor
-> lolo_teleop/nav/cmd_vel -> teleop_mux -> motion gate. teleop_mux MUST be running or the robot does not move.
Neither the mux nor the collision monitor is a safety function.
Needs a robot started with safety_gate:=true, ekf:=true, sensors:=light.
"""
import json
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitution import Substitution
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import LoadComposableNodes, Node, PushRosNamespace
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml

FRAME_KEYS = ('global_frame', 'robot_base_frame', 'base_frame_id', 'odom_frame_id', 'local_frame',
              'base_frame', 'route_frame')


def reversing_overrides(data, reversing):
    """Set planner, controller and smoother of the loaded YAML to drive backwards too, or forward only."""
    if not isinstance(data, dict):
        return data
    out = {key: reversing_overrides(value, reversing) for key, value in data.items()}
    if 'motion_model_for_search' in out:
        out['motion_model_for_search'] = 'REEDS_SHEPP' if reversing else 'DUBIN'
    if 'allow_reversing' in out:            # RPP refuses reversing together with rotate-to-heading
        out['allow_reversing'] = reversing
        out['use_rotate_to_heading'] = False    # the tricycle does not rotate in place [A]
    if 'vx_min' in out and not reversing:   # MPPI
        out['vx_min'] = 0.0
    if 'min_velocity' in out and 'max_velocity' in out:     # velocity smoother
        low = list(out['min_velocity'])
        low[0] = -abs(out['max_velocity'][0]) if reversing else 0.0
        out['min_velocity'] = low
    return out


class NamespacedParams(Substitution):
    """Path of a copy of `source` adjusted for the launch namespace.

    namespace ''        ->  frame `map`,         topic `/scan`
    namespace 'lolo_01' ->  frame `lolo_01/map`, topic `/lolo_01/scan`
    LOLO rule: frame keys and absolute `topic` / `*_topic` values are prefixed, so the YAML needs no
    `namespace` placeholder.
    """

    def __init__(self, source, namespace, allow_reversing='false'):
        super().__init__()
        self._reversing = normalize_to_list_of_substitutions(allow_reversing)
        self._source = normalize_to_list_of_substitutions(source)
        self._namespace = normalize_to_list_of_substitutions(namespace)

    def describe(self):
        return 'NamespacedParams(...)'

    @staticmethod
    def _fill(d, name, key=''):
        if isinstance(d, dict):
            return {k: NamespacedParams._fill(v, name, k) for k, v in d.items()}
        if isinstance(d, str) and name:
            if key in FRAME_KEYS:
                return f'{name}/{d}'
            if (key == 'topic' or key.endswith('_topic')) and d.startswith('/'):
                return f'/{name}{d}'
        return d

    def perform(self, context):
        source = perform_substitutions(context, self._source)
        name = perform_substitutions(context, self._namespace).strip('/')
        with open(source) as f:
            data = yaml.safe_load(f)
        reversing = perform_substitutions(context, self._reversing).lower() == 'true'
        out_dir = os.path.join(tempfile.gettempdir(), 'lolo_navigation')
        os.makedirs(out_dir, exist_ok=True)
        out = os.path.join(out_dir, f"{name or 'single'}_{'reversing' if reversing else 'forward'}_{os.path.basename(source)}")
        with open(out, 'w') as f:
            data = self._fill(data, name)
            yaml.dump(reversing_overrides(data, reversing), f, default_flow_style=False)
        return out


class NamespacedCopy(Substitution):
    """Path of a route graph (.geojson) or behavior tree (.xml) with the frames of the launch namespace.

    Without a namespace the source path is returned unchanged.
    """

    def __init__(self, source, namespace):
        super().__init__()
        self._source = normalize_to_list_of_substitutions(source)
        self._namespace = normalize_to_list_of_substitutions(namespace)

    def describe(self):
        return 'NamespacedCopy(...)'

    def perform(self, context):
        source = perform_substitutions(context, self._source)
        name = perform_substitutions(context, self._namespace).strip('/')
        if not name:
            return source
        with open(source) as f:
            text = f.read()
        if source.endswith('.geojson'):
            graph = json.loads(text)
            for feature in graph['features']:
                properties = feature['properties']
                if 'frame' in properties:
                    properties['frame'] = f"{name}/{properties['frame']}"
            text = json.dumps(graph)
        else:
            text = text.replace('"base_footprint"', f'"{name}/base_footprint"')
        out_dir = os.path.join(tempfile.gettempdir(), 'lolo_navigation')
        os.makedirs(out_dir, exist_ok=True)
        out = os.path.join(out_dir, f'{name}_{os.path.basename(source)}')
        with open(out, 'w') as f:
            f.write(text)
        return out


def generate_launch_description():
    pkg_path = get_package_share_directory('lolo_navigation')

    # Launch configuration
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_composition = LaunchConfiguration('use_composition')
    container_name = LaunchConfiguration('container_name')
    container_name_full = (namespace, '/', container_name)
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    controller_type = LaunchConfiguration('controller_type')
    controller_params_file = LaunchConfiguration('controller_params_file')
    rviz = LaunchConfiguration('rviz')
    allow_reversing = LaunchConfiguration('allow_reversing')
    use_route_server = LaunchConfiguration('use_route_server')
    graph_filepath = LaunchConfiguration('graph_filepath')

    lifecycle_nodes = ['controller_server',
                       'smoother_server',
                       'planner_server',
                       'behavior_server',
                       'bt_navigator',
                       'waypoint_follower',
                       'velocity_smoother',
                       'collision_monitor']
    # route_server after planner_server: its costmap scorer reads the global costmap
    route_lifecycle_nodes = lifecycle_nodes[:3] + ['route_server'] + lifecycle_nodes[3:]

    # Absolute targets: the costmap nodes live one namespace deeper than the servers.
    tf_prefix = PythonExpression(["'/' + '", namespace, "' + '/' if '", namespace, "' else '/'"])
    remappings = [('/tf', [tf_prefix, 'tf']),
                  ('/tf_static', [tf_prefix, 'tf_static'])]

    param_substitutions = {
        'use_sim_time': use_sim_time,
        'autostart': autostart}

    # No root_key: the LOLO YAML uses '/**/<node>' keys, which already match any namespace.
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=NamespacedParams(params_file, namespace, allow_reversing),
            param_rewrites=param_substitutions,
            convert_types=True),
        allow_substs=True)

    # Controller-specific file (controller_server + FollowPath), loaded after
    # configured_params so it overrides the common controller_server settings.
    configured_controller_params = ParameterFile(
        RewrittenYaml(
            source_file=NamespacedParams(controller_params_file, namespace, allow_reversing),
            param_rewrites=param_substitutions,
            convert_types=True),
        allow_substs=True)

    # LOLO behavior trees without Spin and BackUp: free-space, or on the route graph with use_route_server.
    bt_xml = {'default_nav_to_pose_bt_xml': PythonExpression([
        "'", NamespacedCopy(LaunchConfiguration('route_bt_xml'), namespace), "' if '", use_route_server, "'.lower() == 'true' else '",
        os.path.join(pkg_path, 'behavior_trees', 'navigate_no_spin.xml'), "'"])}

    lifecycle_params = {'use_sim_time': use_sim_time,
                        'autostart': autostart,
                        'bond_timeout': 10.0,
                        'node_names': lifecycle_nodes}
    route_lifecycle_params = {**lifecycle_params, 'node_names': route_lifecycle_nodes}
    route_params = [configured_params, {'graph_filepath': NamespacedCopy(graph_filepath, namespace)}]

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declarations = [
        DeclareLaunchArgument('robot_id', default_value='', description='LOLO name of namespace'),
        DeclareLaunchArgument('namespace', default_value=LaunchConfiguration('robot_id'),
                              description='Top level namespace'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Automatically startup the nav2 stack'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg_path, 'config', 'nav2_params.yaml'),
                              description='Full path to the Nav2 parameters file used by all nodes'),
        DeclareLaunchArgument('controller', default_value='rpp', description='Old name of controller_type'),
        DeclareLaunchArgument('controller_type', default_value=LaunchConfiguration('controller'),
                              choices=['rpp', 'mppi', 'vp'],
                              description='Selects config/<controller_type>_controller.yaml'),
        DeclareLaunchArgument('controller_params_file',
                              default_value=[os.path.join(pkg_path, 'config', ''), controller_type,
                                             '_controller.yaml'],
                              description='Full path to the controller params file'),
        DeclareLaunchArgument('use_composition', default_value='False',
                              description='Use composed bringup if True'),
        DeclareLaunchArgument('container_name', default_value='nav2_container',
                              description='Name of the container the nodes load into when composing'),
        DeclareLaunchArgument('use_respawn', default_value='False',
                              description='Respawn nodes if they crash (composition disabled only)'),
        DeclareLaunchArgument('log_level', default_value='info', description='log level'),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz with the Nav2 view'),
        DeclareLaunchArgument('allow_reversing', default_value='auto', choices=['auto', 'true', 'false'],
                              description='Drive backwards; auto = only without the route server (simulation only)'),
        DeclareLaunchArgument('use_route_server', default_value='false',
                              choices=['true', 'True', 'false', 'False'],
                              description='Start the Nav2 route server with the lane graph'),
        DeclareLaunchArgument('route_bt_xml',
                              default_value=os.path.join(pkg_path, 'behavior_trees', 'navigate_on_route_graph.xml'),
                              description='Behavior tree used with use_route_server:=true'),
        DeclareLaunchArgument('graph_filepath',
                              default_value=os.path.join(pkg_path, 'config', 'route', 'warehouse_v2.geojson'),
                              description='Full path of the route graph (GeoJSON, map frame)'),
    ]

    def nav_node(package, executable, name, params, extra_remaps=()):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output='screen',
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=params,
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + list(extra_remaps))

    # controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor
    # -> lolo_teleop/nav/cmd_vel (set in nav2_params.yaml)
    cmd_vel_nav = [('cmd_vel', 'cmd_vel_nav')]
    # Only Wait is loaded; keep the behavior server away from the motion chain.
    cmd_vel_behavior = [('cmd_vel', 'cmd_vel_behavior')]

    load_nodes = GroupAction(
        condition=UnlessCondition(use_composition),
        actions=[
            PushRosNamespace(namespace),
            nav_node('nav2_controller', 'controller_server', 'controller_server',
                     [configured_params, configured_controller_params], cmd_vel_nav),
            nav_node('nav2_smoother', 'smoother_server', 'smoother_server',
                     [configured_params]),
            nav_node('nav2_planner', 'planner_server', 'planner_server',
                     [configured_params]),
            nav_node('nav2_behaviors', 'behavior_server', 'behavior_server',
                     [configured_params], cmd_vel_behavior),
            nav_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator',
                     [configured_params, bt_xml]),
            nav_node('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower',
                     [configured_params]),
            nav_node('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
                     [configured_params], cmd_vel_nav),
            nav_node('nav2_collision_monitor', 'collision_monitor', 'collision_monitor',
                     [configured_params]),
            Node(
                condition=IfCondition(use_route_server),
                package='nav2_route',
                executable='route_server',
                name='route_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=route_params,
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings),
            Node(
                condition=UnlessCondition(use_route_server),
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[lifecycle_params]),
            Node(
                condition=IfCondition(use_route_server),
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[route_lifecycle_params]),
        ]
    )

    def composable(package, plugin, name, params, extra_remaps=()):
        return ComposableNode(package=package, plugin=plugin, name=name, namespace=namespace,
                              parameters=params, remappings=remappings + list(extra_remaps))

    load_composable_nodes = GroupAction(
        condition=IfCondition(use_composition),
        actions=[
            # The container gets the params too: the costmap nodes read them from it.
            Node(
                package='rclcpp_components',
                executable='component_container_isolated',
                name=container_name,
                namespace=namespace,
                output='screen',
                parameters=[configured_params, configured_controller_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings),
            LoadComposableNodes(
                target_container=container_name_full,
                composable_node_descriptions=[
                    composable('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server',
                               [configured_params, configured_controller_params], cmd_vel_nav),
                    composable('nav2_smoother', 'nav2_smoother::SmootherServer', 'smoother_server',
                               [configured_params]),
                    composable('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server',
                               [configured_params]),
                    composable('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server',
                               [configured_params], cmd_vel_behavior),
                    composable('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator',
                               [configured_params, bt_xml]),
                    composable('nav2_waypoint_follower', 'nav2_waypoint_follower::WaypointFollower',
                               'waypoint_follower', [configured_params]),
                    composable('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother',
                               'velocity_smoother', [configured_params], cmd_vel_nav),
                    composable('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor',
                               'collision_monitor', [configured_params]),
                ]),
            LoadComposableNodes(
                condition=UnlessCondition(use_route_server),
                target_container=container_name_full,
                composable_node_descriptions=[
                    composable('nav2_lifecycle_manager', 'nav2_lifecycle_manager::LifecycleManager',
                               'lifecycle_manager_navigation', [lifecycle_params]),
                ]),
            LoadComposableNodes(
                condition=IfCondition(use_route_server),
                target_container=container_name_full,
                composable_node_descriptions=[
                    composable('nav2_route', 'nav2_route::RouteServer', 'route_server', route_params),
                    composable('nav2_lifecycle_manager', 'nav2_lifecycle_manager::LifecycleManager',
                               'lifecycle_manager_navigation', [route_lifecycle_params]),
                ]),
        ]
    )

    rviz_node = Node(
        condition=IfCondition(rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', os.path.join(pkg_path, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': use_sim_time}])

    def check_reversing(context):
        # runs before the nodes: replaces `auto`, so the parameter files are written with true or false
        value = allow_reversing.perform(context)
        if value == 'auto':
            value = 'false' if use_route_server.perform(context).lower() == 'true' else 'true'
            context.launch_configurations['allow_reversing'] = value
        if value != 'true':
            return [LogInfo(msg='FORWARD ONLY: Nav2 does not drive backwards.')]
        return [LogInfo(msg='REVERSING ALLOWED: Nav2 may drive backwards. There is NO rear obstacle sensing.')]

    return LaunchDescription([stdout_linebuf_envvar] + declarations
                             + [OpaqueFunction(function=check_reversing)]
                             + [load_nodes, load_composable_nodes, rviz_node])
