#!/usr/bin/env python3
"""LOLO charge manager: dock at a charging station and confirm charging (docs/10_DOCKING.md 11.4).

Action  charge_dock  lolo_interfaces/action/ChargeDock  (dock_id, skip_navigation, max_retries)

Steps (one attempt):
  1 VALIDATING   dock is a charging dock of a database, the Nav2 and docking servers are reachable
  2 NAVIGATING   Nav2 to the staging pose (skipped with skip_navigation, and on a retry)
  3 GATE         localisation_gate.py: AMCL sure enough?
  4 DOCKING      DockRobot on the server of the dock's type (the server waits for the charging signal itself)
  5 CONFIRMING   battery_state current above the threshold, without a break, for `confirm_hold` seconds
A failed DOCKING or CONFIRMING is followed by UNDOCKING (back to the staging pose) and a new attempt from the
gate, while retries are left. Any other failure ends the workflow where it stands.

Two docking servers exist in simulation: docking_server (tail-first, marker) and docking_server_front (nose-first,
map pose, action names *_front). The dock's `type` in its database selects the server (SERVERS below).
The manager does not know whether the robot carries a pallet: do not start it with a pallet on the forks.

NOT a safety function. No rear obstacle sensing during the undock. No contact sensor exists: charging is a
simulated signal (sim_charger.py). Parameters: dock_database, staging_x_offset, timeouts,
confirm_current / confirm_hold / confirm_timeout, default_retries, gate_max_xy_std / gate_max_yaw_std_deg.
"""
import math
import os
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from lolo_interfaces.action import ChargeDock
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import BatteryState

import docking_manager as dm       # Step, staging_pose, last_message: the tested helpers of the pallet manager

STEPS = ['VALIDATING', 'NAVIGATING', 'GATE', 'DOCKING', 'CONFIRMING']
# dock type -> server actions, and whether the robot stands facing away from the dock at the staging pose
SERVERS = {
    'charging_dock': dict(dock='dock_robot', undock='undock_robot', away=True, marker=True),
    'charging_front': dict(dock='dock_robot_front', undock='undock_robot_front', away=False, marker=False),
}


class ChargeManagerDefaults:
    STAGING_OFFSET = -1.25      # default of the staging_x_offset parameter; the tests compare it with the servers


def charging_staging(dock_pose, offset, away):
    """(x, y, yaw) staging pose. away: facing away from the dock (reverse in); otherwise facing it (drive in)."""
    x, y, yaw = dm.staging_pose(dock_pose, offset)
    if away:
        return x, y, yaw
    return x, y, math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi))


def find_dock(path, dock_id):
    """dict type, pose, frame, marker (int or None) of a charging dock in the database file."""
    try:
        with open(path) as stream:
            docks = (yaml.safe_load(stream) or {}).get('docks') or {}
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'cannot read the dock database {path}: {error}')
    if dock_id not in docks:
        raise ValueError(f'dock {dock_id!r} is not in the dock database (known: {", ".join(docks) or "none"})')
    dock = docks[dock_id]
    dock_type = dock.get('type')
    if dock_type not in SERVERS:
        raise ValueError(f'dock {dock_id!r} is of type {dock_type!r}, not a charging dock ({", ".join(SERVERS)})')
    try:
        pose = tuple(float(v) for v in dock['pose'])
        assert len(pose) == 3
    except (KeyError, TypeError, ValueError, AssertionError):
        raise ValueError(f'dock {dock_id!r}: pose must be [x, y, yaw]')
    marker = None
    if SERVERS[dock_type]['marker']:
        try:
            marker = int(dock['id'])
        except (KeyError, TypeError, ValueError):
            raise ValueError(f'dock {dock_id!r} needs a numeric marker id (id:)')
    return dict(type=dock_type, pose=pose, frame=dock.get('frame', 'map'), marker=marker)


class ChargeDebounce:
    """True once the current has been above the threshold, without a break, for `hold` seconds."""

    def __init__(self, threshold, hold):
        self.threshold, self.hold, self.since = threshold, hold, None

    def update(self, now, current):
        if current is None or not current > self.threshold:      # also NaN
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= self.hold


def should_retry(step, result, attempt, retries):
    """True if another attempt is worth making: a dock that ran and failed, or no steady current, with retries left."""
    if result == 'cancelled':
        return False
    return (step == 'CONFIRMING' or str(result).startswith('docking failed')) and attempt <= retries


def retries_for(requested, default):
    """-1 means the default; anything below -1 is treated like 0."""
    return default if requested == -1 else max(int(requested), 0)


class ChargeManager(Node):
    def __init__(self):
        super().__init__('charge_manager')
        self.database = self.declare_parameter('dock_database', '').value
        # must equal staging_x_offset of the charging plugins in docking_server*.yaml
        self.declare_parameter('staging_x_offset', ChargeManagerDefaults.STAGING_OFFSET)
        self.declare_parameter('default_retries', 2)
        self.declare_parameter('navigate_timeout', 0.0)    # s; 0 = no limit
        self.declare_parameter('gate_timeout', 30.0)
        self.declare_parameter('dock_timeout', 150.0)
        self.declare_parameter('undock_timeout', 120.0)
        self.declare_parameter('gate_max_xy_std', 0.15)
        self.declare_parameter('gate_max_yaw_std_deg', 6.0)
        # ESTIMATES for the simulated signal; a real BMS needs its own values
        self.declare_parameter('confirm_current', 0.5)    # A
        self.declare_parameter('confirm_hold', 2.0)          # s, ROS time
        self.declare_parameter('confirm_timeout', 20.0)         # s, wall time
        self.busy = False
        self.step = None
        self.battery = (None, None)         # (ROS time [s] of the message, current [A])
        group = ReentrantCallbackGroup()
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=group)
        self.server_clients = {}
        for spec in SERVERS.values():
            self.server_clients[spec['dock']] = ActionClient(self, DockRobot, spec['dock'], callback_group=group)
            self.server_clients[spec['undock']] = ActionClient(self, UndockRobot, spec['undock'], callback_group=group)
        self.aruco_set = self.create_client(SetParameters, 'aruco_node/set_parameters', callback_group=group)
        self.create_subscription(BatteryState, 'battery_state', self.on_battery, 10, callback_group=group)
        self.server = ActionServer(self, ChargeDock, 'charge_dock', self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=group)
        self.get_logger().info('charge manager ready: action charge_dock')

    def on_goal(self, goal):
        if self.busy:
            self.get_logger().warn('rejected: a workflow is already running')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def on_battery(self, msg):
        self.battery = (self.now(), msg.current)

    def param(self, name):
        """Current value of a parameter: read at every use, so `ros2 param set` takes effect at the next goal."""
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- helpers (the first three follow docking_manager.py) -------------------------------------
    def run_step(self, handle, script, args, timeout, extra_ros=()):
        """(exit code or None-like text, text). 'cancelled' / 'timeout': the step has been stopped."""
        sim = str(self.get_parameter('use_sim_time').value).lower()
        ros = ['--ros-args', '-p', f'use_sim_time:={sim}', *dm.namespace_ros_args(self.get_namespace()), *extra_ros]
        step = self.step = dm.Step([os.path.join(dm.HERE, script), *args, *ros],
                                       dict(os.environ, PYTHONUNBUFFERED='1'))
        end = time.monotonic() + timeout
        while step.poll() is None:
            if handle.is_cancel_requested:
                step.stop()
                return 'cancelled', step.text
            if time.monotonic() > end:
                step.stop()
                return 'timeout', step.text
            time.sleep(0.1)
        time.sleep(0.2)
        return step.poll(), step.text

    def run_navigation(self, handle, frame, pose, timeout):
        """True, or an error text. Returns only after the Nav2 goal has ended."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame
        goal.pose.pose.position.x, goal.pose.pose.position.y = pose[0], pose[1]
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        send = self.nav_client.send_goal_async(goal)
        end = time.monotonic() + 10.0
        while not send.done():
            if time.monotonic() > end:
                return 'no answer from Nav2'
            time.sleep(0.05)
        accepted = send.result()
        if not accepted.accepted:
            return 'Nav2 rejected the staging goal'
        result = accepted.get_result_async()
        end = time.monotonic() + timeout if timeout > 0 else math.inf       # 0 = no time limit
        seen = time.monotonic()
        problem = None
        while not result.done():
            if self.nav_client.server_is_ready():
                seen = time.monotonic()
            elif time.monotonic() - seen > 10.0:
                return 'the Nav2 action server disappeared: check the robot'
            if problem is None and (handle.is_cancel_requested or time.monotonic() > end):
                problem = 'cancelled' if handle.is_cancel_requested else f'navigation took longer than {timeout:.0f} s'
                accepted.cancel_goal_async()
                end = time.monotonic() + 15.0
            elif problem and time.monotonic() > end:
                return f'{problem}, and Nav2 did not confirm the stop: check the robot'
            time.sleep(0.05)
        if problem:
            return problem
        if result.result().status != GoalStatus.STATUS_SUCCEEDED:
            return 'navigation to the staging pose failed (no path, or the controller gave up)'
        return True

    def run_server_action(self, handle, name, goal, timeout, what):
        """True, or an error text, for a DockRobot or UndockRobot goal on the named server."""
        client = self.server_clients[name]
        if not client.wait_for_server(timeout_sec=5.0):
            return f'{what} server not available ({name})'
        send = client.send_goal_async(goal)
        end = time.monotonic() + timeout
        while not send.done():
            if time.monotonic() > end or handle.is_cancel_requested:
                return 'cancelled' if handle.is_cancel_requested else f'no answer from the {what} server'
            time.sleep(0.05)
        accepted = send.result()
        if not accepted.accepted:
            return f'{what} goal rejected'
        result = accepted.get_result_async()
        while not result.done():
            if handle.is_cancel_requested or time.monotonic() > end:
                accepted.cancel_goal_async()
                time.sleep(2.0)
                return 'cancelled' if handle.is_cancel_requested else f'{what} took longer than {timeout:.0f} s'
            time.sleep(0.05)
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.success:
            return f'{what} failed, error code {response.result.error_code}'
        return True

    def confirm_charging(self, handle):
        """True, or a failure text: the current stays above the threshold for confirm_hold seconds."""
        debounce = ChargeDebounce(self.param('confirm_current'), self.param('confirm_hold'))
        end = time.monotonic() + self.param('confirm_timeout')
        while time.monotonic() < end:
            if handle.is_cancel_requested:
                return 'cancelled'
            stamp, current = self.battery
            fresh = stamp is not None and self.now() - stamp < 1.0
            if debounce.update(self.now(), current if fresh else None):
                return True
            time.sleep(0.1)
        return (f'no steady charging current (above {self.param("confirm_current")} A for {self.param("confirm_hold")} s) '
                f'within {self.param("confirm_timeout"):.0f} s; last reading {self.battery[1]} A')

    def set_target_marker(self, marker):
        """Point the ArUco node at marker `marker` (its aruco_dock_pose). None if done, else the problem as text."""
        if not self.aruco_set.wait_for_service(timeout_sec=3.0):
            return 'the ArUco node is not available (service aruco_node/set_parameters)'
        value = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(marker))
        future = self.aruco_set.call_async(SetParameters.Request(
            parameters=[Parameter(name='target_marker_id', value=value)]))
        end = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < end:
            time.sleep(0.05)
        if not future.done():
            return 'the ArUco node did not answer when setting target_marker_id'
        result = future.result().results[0]
        return None if result.successful else f'the ArUco node refused target_marker_id {marker}: {result.reason}'

    # ---- the workflow ----------------------------------------------------------------------------
    def execute(self, handle):
        try:
            return self.workflow(handle)
        finally:
            self.step = None
            self.busy = False

    def workflow(self, handle):
        out = ChargeDock.Result()
        out.charging_current = float('nan')
        feedback = ChargeDock.Feedback()
        state = {'name': 'VALIDATING', 'attempt': 0}

        def tell(name, message):
            state['name'] = name
            feedback.state, feedback.message, feedback.attempt = name, message, state['attempt']
            feedback.progress = (STEPS.index(name) / len(STEPS)) if name in STEPS else STEPS.index('DOCKING') / len(STEPS)
            handle.publish_feedback(feedback)
            self.get_logger().info(f'{name}: {message}')

        def end(ok, message):
            out.success, out.state, out.message = ok, ('DONE' if ok else state['name']), message
            out.attempts = state['attempt']
            if self.battery[1] is not None:
                out.charging_current = float(self.battery[1])
            if ok:
                handle.succeed()
            elif handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            if ok:
                self.get_logger().info(f'{out.state}: {message}')
            else:
                self.get_logger().error(f'{out.state}: {message}')
            return out

        request = handle.request
        tell('VALIDATING', f'checking dock {request.dock_id}')
        try:
            info = find_dock(self.database, request.dock_id)
        except ValueError as error:
            return end(False, str(error))
        spec = SERVERS[info['type']]
        retries = retries_for(request.max_retries, self.param('default_retries'))
        if not self.server_clients[spec['dock']].wait_for_server(timeout_sec=5.0) or \
                not self.server_clients[spec['undock']].wait_for_server(timeout_sec=5.0):
            return end(False, f'docking server not available ({spec["dock"]}): nothing was moved')
        if not request.skip_navigation and not self.nav_client.wait_for_server(timeout_sec=5.0):
            return end(False, 'Nav2 is not available: nothing was moved')
        if info['marker'] is not None:
            problem = self.set_target_marker(info['marker'])      # no manual `ros2 param set` needed
            if problem:
                return end(False, f'{problem}. Nothing was moved')
        target = charging_staging(info['pose'], self.param('staging_x_offset'), spec['away'])

        while True:
            state['attempt'] += 1
            first = state['attempt'] == 1
            if first and not request.skip_navigation:
                tell('NAVIGATING', f'to the staging pose x {target[0]:.2f}, y {target[1]:.2f}, '
                                   f'yaw {math.degrees(target[2]):.0f} deg ({info["frame"]})')
                result = self.run_navigation(handle, info['frame'], target, self.param('navigate_timeout'))
                if result is not True:
                    return end(False, f'{result}. Docking was not started')

            tell('GATE', 'is the localisation sure enough?')
            code, text = self.run_step(handle, 'localisation_gate.py', [], self.param('gate_timeout'),
                                       ['-p', f'max_xy_std:={self.param("gate_max_xy_std")}', '-p', f'max_yaw_std_deg:={self.param("gate_max_yaw_std_deg")}'])
            if code != 0:
                if code == 'cancelled' or code == 2:
                    return end(False, 'cancelled during the localisation gate')
                detail = dm.last_message(text)
                return end(False, f'localisation gate {"timed out" if code == "timeout" else "refused"}'
                                  + (f': {detail}' if detail else '') + '. The robot did not dock')

            tell('DOCKING', f'dock {request.dock_id} with {spec["dock"]}')
            result = self.run_server_action(
                handle, spec['dock'], DockRobot.Goal(use_dock_id=True, dock_id=request.dock_id,
                                                     navigate_to_staging_pose=False), self.param('dock_timeout'), 'docking')
            if result is True:
                tell('CONFIRMING', 'is the charging current steady?')
                result = self.confirm_charging(handle)
                if result is True:
                    return end(True, f'charging at {request.dock_id} after {state["attempt"]} attempt(s)')
            if result == 'cancelled' or handle.is_cancel_requested:
                return end(False, f'cancelled during {state["name"]}; the robot stays where it is')
            # only a dock that ran and failed, or no steady current, is worth another attempt
            if not should_retry(state['name'], result, state['attempt'], retries):
                return end(False, f'{result}. Attempts made: {state["attempt"]} of {retries + 1}; '
                                  'the robot may be at or in the station: check before moving')
            tell('UNDOCKING', f'attempt {state["attempt"]} failed ({result}); backing out to the staging pose')
            undone = self.run_server_action(handle, spec['undock'], UndockRobot.Goal(dock_type=info['type']),
                                            self.param('undock_timeout'), 'undocking')
            if undone is not True and not handle.is_cancel_requested:
                # the server only undocks a robot that is charging; after a dock that never charged it refuses
                tell('UNDOCKING', f'undock refused ({undone}); driving to the staging pose with Nav2 instead')
                if not self.nav_client.wait_for_server(timeout_sec=5.0):
                    return end(False, f'{undone}; Nav2 is not available to back out. Check the robot before moving')
                undone = self.run_navigation(handle, info['frame'], target, self.param('navigate_timeout'))
            if undone is not True:
                return end(False, f'{undone}. The robot may still be at the station: check before moving')


def main():
    rclpy.init()
    node = ChargeManager()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node.step is not None:
            node.step.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
