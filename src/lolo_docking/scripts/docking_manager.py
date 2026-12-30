#!/usr/bin/env python3
"""LOLO docking manager: pick one pallet at one dock (stage D4b).

Action  dock_pallet  lolo_interfaces/action/DockPallet  (dock_id)

Steps, each one a program that was tested on its own (docs/10_DOCKING.md):
  1 VALIDATING    dock in the dock database with a marker id and a lift height, lift action reachable
    NAVIGATING    always: Nav2 drives to the staging pose; the workflow goes on only if Nav2 reports success
  2 DOCKING       dock_verified.py  (DockRobot, camera check, retries)
  3 INSERTING     insert_forks.py   (straight reverse, stop conditions)
  4 LIFTING       lift_supervisor/set_fork_height to the dock's `lift:` height
  5 CARRYING_OUT  insert_forks.py --retract <inserted distance>  (the pallet leaves with the forks)
A dock with beam_height (pallet on a rack beam) adds RAISING before DOCKING (forks to beam + 0.065 m, and
insert_forks.py --fork-height) and LOWERING after CARRYING_OUT (back to the carry height). If any step fails
while the forks are raised, the result says so.
Every step must succeed. The first failure ends the workflow: nothing moves afterwards and the result says
where it stopped. Cancel stops the running step (the programs stop the robot on SIGINT).

The steps run as separate processes on purpose: their stop logic stays the tested code, and a
cancel is a SIGINT. The manager adds no new motion code.

NOT a safety function. After a failure the forks may still be in the pallet or raised; look before moving.
Parameters: dock_database (path), lift_min / lift_max (m, ESTIMATED limits for a pick height; above the beam
for a rack dock), fork_height_max,
            step timeouts, use_sim_time (passed on to the steps).
"""
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point32, Polygon, PolygonStamped
from lolo_interfaces.action import DockPallet, SetLiftHeight
from nav2_msgs.action import DockRobot, NavigateToPose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

HERE = os.path.dirname(os.path.abspath(__file__))
STEPS = ['VALIDATING', 'NAVIGATING', 'DOCKING', 'CORRECTING', 'INSERTING', 'LIFTING', 'CARRYING_OUT']
STEPS_RACK = ['VALIDATING', 'NAVIGATING', 'RAISING', 'DOCKING', 'CORRECTING', 'INSERTING', 'LIFTING', 'CARRYING_OUT',
              'LOWERING']      # a pick from a rack beam (dock key beam_height)
STEPS_DROP = ['VALIDATING', 'NAVIGATING', 'GATE', 'DOCKING', 'LOWERING', 'EXITING', 'CHECKING']
STEPS_DROP_UNCHECKED = [s for s in STEPS_DROP if s != 'CHECKING']      # drop_check_placement: false
CARRY_RISE = 0.15       # m, tine top above the beam while a pallet is carried to a rack slot: pallet bottom 0.05 m above it
RACK_RELEASE_RISE = (0.045, 0.08)   # m, allowed tine top above the beam after the pallet is set down (ESTIMATED: 0.065)


def drop_steps(rack, check):
    """Step names of a drop, for the progress feedback. rack: the slot is on a beam (dock key beam_height)."""
    steps = ['VALIDATING', 'NAVIGATING', 'GATE'] + (['RAISING'] if rack else []) + ['DOCKING', 'LOWERING', 'EXITING']
    return steps + (['STOWING'] if rack else []) + (['CHECKING'] if check else [])


def drop_problem(lift, beam_height, fork_max):
    """Reason this release height cannot be used, or None. lift: tine top above the floor once the pallet is set down."""
    if beam_height <= 0.0:
        if lift > RELEASE_MAX:
            return f'release height {lift:.3f} m is above {RELEASE_MAX} m: the forks must go down'
        return None
    low, high = RACK_RELEASE_RISE
    if not low - 1e-9 <= lift - beam_height <= high + 1e-9:
        return (f'release height {lift:.3f} m must be {low:.3f} to {high:.3f} m above the beam ({beam_height:.3f} m)')
    if beam_height + CARRY_RISE > fork_max:
        return f'carry height {beam_height + CARRY_RISE:.3f} m is above the highest usable fork height {fork_max:.3f} m'
    return None


def drop_approach_height(beam_height):
    """Tine top [m] while carrying the pallet to a slot on a beam, or None for a floor slot (forks stay low)."""
    return beam_height + CARRY_RISE if beam_height > 0.0 else None


def drop_release_limit(lift, beam_height):
    """Highest tine top [m] that still counts as 'set down' after the lowering."""
    return RELEASE_MAX if beam_height <= 0.0 else lift + 0.02
RELEASE_MAX = 0.06      # m, tine top above the floor at which the forks count as down (0.045 down, PROVISIONAL)
MAX_RETRACT = 1.30      # insert_forks.py refuses more
SLOT_STEP = 30          # marker id % 30 identifies the pallet (see dock_verified.py; = ID_STEP of lolo_perception)
FORKS_DOWN = 0.045      # tine top above the floor, PROVISIONAL (CAD)
TINE_CLEARANCE = 0.065  # m, tine top above the pallet bottom while entering: 0.045 tine + 0.02 gap (pallet opening is
                        # 0.100 m high); ESTIMATED, rack-level picks (docs/10_DOCKING.md section 13)


def namespace_ros_args(namespace):
    """ROS arguments that keep a step program on the same robot as its manager. Empty for a single robot.

    The programs are separate processes, so they get none of the launch remaps: TF of this robot and the
    prefixed frame names are given here.
    """
    if namespace == '/':
        return []
    name = namespace.strip('/')
    return ['-r', f'__ns:={namespace}', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static',
            '-p', f'base_frame:={name}/base_footprint', '-p', f'map_frame:={name}/map']


def staging_pose(dock_pose, offset):
    """(x, y, yaw) of the staging pose: `offset` m along the dock direction, facing away from the pallet."""
    x, y, yaw = dock_pose
    away = yaw + math.pi
    return x + offset * math.cos(yaw), y + offset * math.sin(yaw), math.atan2(math.sin(away), math.cos(away))


def footprint_points(front, rear, half_width):
    """Corners (x, y) of the rectangular footprint in base_footprint; rear is negative (the forks trail at -x)."""
    return [(front, half_width), (front, -half_width), (rear, -half_width), (rear, half_width)]


def footprint_length(points):
    """Longest edge of a footprint polygon. It does not change when the polygon is moved or turned."""
    if len(points) < 3:
        return 0.0
    return max(math.dist(a, b) for a, b in zip(points, points[1:] + points[:1]))


def load_dock_info(path, dock_id):
    """Dict marker, lift, type, operation, slot of a dock in the database file, or raise ValueError saying what is wrong.

    operation: 'pick' (default) or 'drop'. A drop dock also needs slot: [x, y, yaw], the pallet centre in the map
    (yaw: direction from the robot into the pallet); marker is then the pallet id for the placement check.
    """
    try:
        with open(path) as stream:
            docks = (yaml.safe_load(stream) or {}).get('docks') or {}
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'cannot read the dock database {path}: {error}')
    if dock_id not in docks:
        raise ValueError(f'dock {dock_id!r} is not in the dock database (known: {", ".join(docks) or "none"})')
    dock = docks[dock_id]
    operation = dock.get('operation', 'pick')
    try:
        marker = int(dock['id']) % SLOT_STEP
    except (KeyError, TypeError, ValueError):
        if operation == 'drop' and 'id' not in dock:
            marker = None           # a drop needs no id unless the placement check is on (drop_check_placement)
        else:
            raise ValueError(f'dock {dock_id!r} has no numeric marker id')
    if 'lift' not in dock:
        raise ValueError(f'dock {dock_id!r} has no lift height (key lift:, tine top above the floor in m)')
    try:
        lift = float(dock['lift'])
    except (TypeError, ValueError):
        raise ValueError(f'dock {dock_id!r}: lift must be a number')
    try:
        pose = tuple(float(v) for v in dock['pose']) if 'pose' in dock else None
        assert pose is None or len(pose) == 3
    except (TypeError, ValueError, AssertionError):
        raise ValueError(f'dock {dock_id!r}: pose must be [x, y, yaw]')
    if operation not in ('pick', 'drop'):
        raise ValueError(f'dock {dock_id!r}: operation must be pick or drop, not {operation!r}')
    slot = None
    if operation == 'drop':
        try:
            slot = tuple(float(v) for v in dock['slot'])
            assert len(slot) == 3
        except (KeyError, TypeError, ValueError, AssertionError):
            raise ValueError(f'dock {dock_id!r}: a drop dock needs slot: [x, y, yaw] (pallet centre in the map)')
    reference = None
    if 'reference' in dock:
        try:
            reference = tuple(float(v) for v in dock['reference'])
            assert len(reference) == 3
        except (TypeError, ValueError, AssertionError):
            raise ValueError(f'dock {dock_id!r}: reference must be [x, y, yaw] (surveyed pallet centre in the map)')
    try:
        beam_height = float(dock.get('beam_height', 0.0))
        assert beam_height >= 0.0
    except (TypeError, ValueError, AssertionError):
        raise ValueError(f'dock {dock_id!r}: beam_height must be a number >= 0 (beam top above the floor, m)')
    return dict(marker=marker, lift=lift, beam_height=beam_height, type=dock.get('type', 'pallet_dock'), operation=operation, slot=slot,
                reference=reference, pose=pose, frame=dock.get('frame', 'map'))


def lift_problem(height, lift_min, lift_max):
    if not lift_min <= height <= lift_max:
        return f'lift height {height:.3f} m is outside {lift_min:.3f} to {lift_max:.3f} m'
    return None


def approach_height(beam_height):
    """Tine top [m] for entering a pallet that rests on a beam, or None for a floor pallet (forks stay down)."""
    return beam_height + TINE_CLEARANCE if beam_height > 0.0 else None


def carry_height(lift, beam_height):
    """Tine top [m] to lower to after the pull-out: the same rise above the floor as a floor pick."""
    return lift - beam_height


def pick_problem(lift, beam_height, lift_min, lift_max, fork_max):
    """Reason this pick height cannot be used, or None. lift is the absolute tine top after lifting.

    lift_min / lift_max apply to the rise above the beam (the whole lift for a floor pallet); fork_max is the
    highest tine top the lift can reach with a margin.
    """
    problem = lift_problem(lift - beam_height, lift_min, lift_max)
    if problem:
        return problem + (f' above the beam ({beam_height:.3f} m)' if beam_height > 0.0 else '')
    if lift > fork_max:
        return f'lift height {lift:.3f} m is above the highest usable fork height {fork_max:.3f} m'
    return None


def inserted_distance(text):
    """Distance in metres from the 'INSERTED x m' line of insert_forks.py, or None."""
    found = re.findall(r'INSERTED (\d+\.\d+) m', text)
    return float(found[-1]) if found else None


def retract_problem(distance):
    if distance is None:
        return 'the insertion did not report a distance'
    if not 0.0 < distance <= MAX_RETRACT:
        return f'inserted distance {distance:.3f} m cannot be pulled out in one step (limit {MAX_RETRACT} m)'
    return None


def last_message(text):
    """Last log message of a step, without the time and node prefix."""
    lines = [l.split(']: ', 1)[-1].strip() for l in text.splitlines() if '[INFO]' in l or '[ERROR]' in l or '[WARN]' in l]
    return lines[-1] if lines else ''


class Step:
    """One program, run in its own process group; stdout and stderr are collected."""

    def __init__(self, args, env):
        self.text = ''
        self.process = subprocess.Popen([sys.executable, *args], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                        text=True, env=env, start_new_session=True)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.process.stdout:
            self.text += line

    def poll(self):
        return self.process.poll()

    def stop(self):
        """SIGINT: the programs stop the robot and exit; then TERM, then KILL."""
        for sig, wait in ((signal.SIGINT, 12.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
            if self.process.poll() is not None:
                break
            try:
                os.killpg(self.process.pid, sig)
            except ProcessLookupError:
                break
            end = time.monotonic() + wait
            while self.process.poll() is None and time.monotonic() < end:
                time.sleep(0.1)
        time.sleep(0.2)


class DockingManager(Node):
    def __init__(self):
        super().__init__('docking_manager')
        self.database = self.declare_parameter('dock_database', '').value
        self.lift_min = self.declare_parameter('lift_min', 0.13).value    # ESTIMATED: pallet underside 0.100 m
        self.lift_max = self.declare_parameter('lift_max', 0.30).value    # ESTIMATED carrying height
        # highest usable tine top: lift supervisor reaches 0.045 + 2 x 1.0 = 2.045 m (PROVISIONAL), less a margin
        self.fork_max = self.declare_parameter('fork_height_max', 2.0).value
        self.t_dock = self.declare_parameter('dock_timeout', 300.0).value
        self.t_insert = self.declare_parameter('insert_timeout', 150.0).value
        self.t_lift = self.declare_parameter('lift_timeout', 60.0).value
        self.t_carry = self.declare_parameter('carry_timeout', 150.0).value
        # cruise speeds of insert_forks.py [m/s]; 0.05 is the tested value, the script refuses above 0.15. An insertion
        # slows to 0.05 over its last 0.15 m. The pull-out (pick carry-out and drop exit) keeps its speed.
        self.insert_speed = self.declare_parameter('insert_speed', 0.05).value
        # drop: look for the dropped pallet's markers afterwards (needs the dock's id: = the pallet that is carried)
        self.check_placement = self.declare_parameter('drop_check_placement', False).value
        self.retract_speed = self.declare_parameter('retract_speed', 0.05).value
        # raising to or lowering from a rack beam: 1.875 x 0.7 m / 0.04 m/s = about 33 s of simulation time (lift_supervisor
        # profile_factor 1.875); the limit is wall time, so allow for a real-time factor below 1
        self.t_rack_lift = self.declare_parameter('rack_lift_timeout', 150.0).value
        # NAVIGATING: offset must equal staging_x_offset of the pick plugin in docking_server.yaml
        self.staging_offset = self.declare_parameter('staging_x_offset', -1.25).value
        self.drop_staging_offset = self.declare_parameter('drop_staging_x_offset', -1.45).value
        self.t_nav = self.declare_parameter('navigate_timeout', 0.0).value     # s; 0 = no limit, wait for Nav2
        self.carrying = False       # known only from this node's own picks and drops
        # NAVIGATING with a pallet (drop): Nav2 is given a longer footprint while the pallet is carried.
        # front, rear (empty) and half width must match footprint: in nav2_params.yaml.
        self.fp_front = self.declare_parameter('footprint_front', 1.16).value
        self.fp_rear = self.declare_parameter('footprint_rear', -1.31).value
        self.fp_half = self.declare_parameter('footprint_half_width', 0.51).value
        # pallet end 0.905 + 0.6 = 1.505 m behind base_footprint, plus the same 0.05 m margin
        self.fp_rear_loaded = self.declare_parameter('footprint_rear_loaded', -1.56).value
        # localisation correction at the pick, only for docks with reference: (read at every goal)
        self.declare_parameter('correct_pose', True)
        self.t_correct = self.declare_parameter('correct_timeout', 40.0).value
        # drop-off (stage D6): limits are ESTIMATES, see docs/10_DOCKING.md 10.13
        self.gate_xy = self.declare_parameter('gate_max_xy_std', 0.15).value          # m
        self.gate_yaw = self.declare_parameter('gate_max_yaw_std_deg', 6.0).value     # deg
        self.exit_distance = self.declare_parameter('drop_exit_distance', 1.15).value  # m: tines 0.96 m inside the pallet
        self.t_gate = self.declare_parameter('gate_timeout', 30.0).value
        self.t_drop_dock = self.declare_parameter('drop_dock_timeout', 150.0).value
        self.t_exit = self.declare_parameter('exit_timeout', 150.0).value
        self.t_check = self.declare_parameter('check_timeout', 60.0).value
        # s, wall time: odometry silence that stops the insertion, pull-out and drop exit (insert_forks.py)
        self.odom_timeout = self.declare_parameter('odom_timeout', 0.5).value
        self.busy = False
        self.step = None
        group = ReentrantCallbackGroup()
        self.lift_client = ActionClient(self, SetLiftHeight, 'lift_supervisor/set_fork_height', callback_group=group)
        self.dock_client = ActionClient(self, DockRobot, 'dock_robot', callback_group=group)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=group)
        # the dock decides which pallet the ArUco node publishes aruco_dock_pose for
        self.aruco_set = self.create_client(SetParameters, 'aruco_node/set_parameters', callback_group=group)
        self.footprint_pubs, self.footprints = [], {}
        for name in ('local_costmap', 'global_costmap'):
            self.footprint_pubs.append(self.create_publisher(Polygon, f'{name}/footprint', 1))
            self.create_subscription(PolygonStamped, f'{name}/published_footprint',
                                     lambda msg, key=name: self.footprints.__setitem__(
                                         key, [(p.x, p.y) for p in msg.polygon.points]),
                                     1, callback_group=group)
        self.server = ActionServer(self, DockPallet, 'dock_pallet', self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=group)
        self.get_logger().info('docking manager ready: action dock_pallet')

    def on_goal(self, goal):
        if self.busy:
            self.get_logger().warn('rejected: a workflow is already running')
            return GoalResponse.REJECT
        self.busy = True        # held from here, so two goals cannot both pass
        return GoalResponse.ACCEPT

    # ---- helpers -----------------------------------------------------------------------------
    def child_environment(self):
        sim = self.get_parameter('use_sim_time').value
        return dict(os.environ, PYTHONUNBUFFERED='1'), ['--ros-args', '-p', f'use_sim_time:={str(sim).lower()}',
                                                         *namespace_ros_args(self.get_namespace())]

    def run_step(self, handle, script, args, timeout, extra_ros=()):
        """(exit code or None, text). None: cancelled or timed out; the step has been stopped."""
        env, ros = self.child_environment()
        step = self.step = Step([os.path.join(HERE, script), *args, *ros, *extra_ros], env)
        end = time.monotonic() + timeout
        while step.poll() is None:
            if handle.is_cancel_requested:
                step.stop()
                return 'cancelled', step.text
            if time.monotonic() > end:
                self.get_logger().error(f'{script}: no result after {timeout:.0f} s, stopping it')
                step.stop()
                return 'timeout', step.text
            time.sleep(0.1)
        time.sleep(0.2)
        return step.poll(), step.text

    def run_dock_action(self, handle, dock_id, timeout):
        """True, or an error text. DockRobot to a dock of the database, without navigating to the staging pose."""
        if not self.dock_client.wait_for_server(timeout_sec=5.0):
            return 'docking server not available'
        send = self.dock_client.send_goal_async(DockRobot.Goal(use_dock_id=True, dock_id=dock_id,
                                                               navigate_to_staging_pose=False))
        end = time.monotonic() + timeout
        while not send.done():
            if time.monotonic() > end or handle.is_cancel_requested:
                return 'cancelled' if handle.is_cancel_requested else 'no answer from the docking server'
            time.sleep(0.05)
        goal = send.result()
        if not goal.accepted:
            return 'docking goal rejected'
        result = goal.get_result_async()
        while not result.done():
            if handle.is_cancel_requested or time.monotonic() > end:
                goal.cancel_goal_async()
                time.sleep(2.0)
                return 'cancelled' if handle.is_cancel_requested else f'docking took longer than {timeout:.0f} s'
            time.sleep(0.05)
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.success:
            return f'docking failed, error code {response.result.error_code}'
        return True

    def run_navigation(self, handle, frame, pose, timeout):
        """True, or an error text. Returns only after the Nav2 goal has ended, so docking never overlaps it."""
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

    def set_footprint(self, rear, timeout=5.0):
        """Give both Nav2 costmaps a footprint with this rear edge. True only when both publish the new length."""
        polygon = Polygon(points=[Point32(x=float(x), y=float(y))
                                  for x, y in footprint_points(self.fp_front, rear, self.fp_half)])
        self.footprints.clear()
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for publisher in self.footprint_pubs:
                publisher.publish(polygon)
            time.sleep(0.5)
            # the costmap adds footprint_padding (0.01 m each side): allow 0.06 m, the loaded one is 0.25 m longer
            seen = [footprint_length(points) for points in list(self.footprints.values())]
            if len(seen) == len(self.footprint_pubs) and all(abs(v - (self.fp_front - rear)) < 0.06 for v in seen):
                return True
        return False

    def run_lift(self, handle, height, timeout=None):
        """(True or an error text, final height)."""
        if not self.lift_client.wait_for_server(timeout_sec=5.0):
            return 'lift action not available', None
        send = self.lift_client.send_goal_async(SetLiftHeight.Goal(fork_height=height))
        limit = self.t_lift if timeout is None else timeout
        end = time.monotonic() + limit
        while not send.done():
            if time.monotonic() > end or handle.is_cancel_requested:
                return ('cancelled' if handle.is_cancel_requested else 'no answer from the lift'), None
            time.sleep(0.05)
        goal = send.result()
        if not goal.accepted:
            return 'lift goal rejected', None
        result = goal.get_result_async()
        while not result.done():
            if handle.is_cancel_requested or time.monotonic() > end:
                goal.cancel_goal_async()
                time.sleep(1.0)
                return ('cancelled' if handle.is_cancel_requested else f'lift took longer than {limit:.0f} s'), None
            time.sleep(0.05)
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.success:
            return f'lift failed: {response.result.message}', response.result.final_fork_height
        return True, response.result.final_fork_height

    # ---- the workflow ------------------------------------------------------------------------
    def execute(self, handle):
        try:
            return self.workflow(handle)
        finally:
            self.step = None
            self.busy = False

    def set_target_marker(self, marker):
        """Point the ArUco node at pallet `marker` (its aruco_dock_pose). None if done, else the problem as text."""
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

    def workflow(self, handle):
        out = DockPallet.Result()
        out.final_fork_height = float('nan')
        feedback = DockPallet.Feedback()
        state = {'name': 'VALIDATING', 'height': float('nan'), 'carried': 0.0, 'steps': STEPS, 'raised': False}

        def tell(name, message):
            state['name'] = name
            feedback.state, feedback.message = name, message
            steps = state['steps']
            feedback.progress = (steps.index(name) / len(steps)) if name in steps else 1.0
            handle.publish_feedback(feedback)
            self.get_logger().info(f'{name}: {message}')

        def end(ok, message):
            if state['raised'] and not ok:
                message += '. THE FORKS ARE RAISED (rack pick): lower them before any drive (lift_supervisor set_fork_height)'
            out.success, out.state, out.message = ok, ('DONE' if ok else state['name']), message
            out.final_fork_height, out.carried_distance = state['height'], state['carried']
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

        def stopped(code, name, text):
            """None if the step succeeded, else the failure message."""
            if code == 0:
                return None
            if code == 'cancelled' or code == 2:
                return f'cancelled during {name}'
            detail = last_message(text)
            return f'{name} {"timed out" if code == "timeout" else "failed"}' + (f': {detail}' if detail else '')

        def drop(info):
            """Put the carried pallet down at a slot: navigate, gate, dock to the map pose, lower, drive out, check."""
            beam, approach = info['beam_height'], drop_approach_height(info['beam_height'])
            state['steps'] = drop_steps(approach is not None, self.check_placement)
            if self.check_placement and info['marker'] is None:
                return end(False, f'dock {handle.request.dock_id!r} has no id: the placement check needs the carried '
                                  f'pallet number (or set drop_check_placement: false). Nothing was moved')
            dock_id, lift_down = handle.request.dock_id, info['lift']
            problem = drop_problem(lift_down, beam, self.fork_max)
            if problem:
                return end(False, problem)
            where = 'on the rack beam' if approach is not None else 'on the floor'
            if not self.lift_client.wait_for_server(timeout_sec=5.0):
                return end(False, 'lift supervisor not available: nothing was moved')
            if not self.dock_client.wait_for_server(timeout_sec=5.0):
                return end(False, 'docking server not available: nothing was moved')
            raised = 'The pallet is on the forks, raised'

            if not self.nav_client.wait_for_server(timeout_sec=5.0):
                return end(False, f'Nav2 is not available: nothing was moved; {raised.lower()}')
            target = staging_pose(info['pose'], self.drop_staging_offset)
            tell('NAVIGATING', f'carrying the pallet to the staging pose x {target[0]:.2f}, y {target[1]:.2f}, '
                               f'yaw {math.degrees(target[2]):.0f} deg ({info["frame"]})')
            if not self.set_footprint(self.fp_rear_loaded):
                return end(False, 'Nav2 did not take the loaded footprint: nothing was moved. '
                                  f'{raised}; restart the launch before using Nav2 again')
            result = self.run_navigation(handle, info['frame'], target, self.t_nav)
            if result is not True:
                return end(False, f'{result}. Docking was not started. {raised}; '
                                  'Nav2 keeps the loaded footprint')

            tell('GATE', 'is the localisation sure enough?')
            code, text = self.run_step(handle, 'localisation_gate.py', [], self.t_gate,
                                       ['-p', f'max_xy_std:={self.gate_xy}', '-p', f'max_yaw_std_deg:={self.gate_yaw}'])
            failure = stopped(code, 'localisation gate', text)
            if failure:
                return end(False, f'{failure}. The robot is at the staging pose; {raised.lower()}')

            if approach is not None:
                tell('RAISING', f'raising the pallet to {approach:.3f} m (beam {beam:.3f} m)')
                state['raised'] = True
                result, height = self.run_lift(handle, approach, self.t_rack_lift)
                if height is not None:
                    state['height'] = height
                if result is not True or height is None or abs(height - approach) > 0.02:
                    reason = result if result is not True else f'forks at {height} m, expected {approach:.3f} m'
                    return end(False, f'{reason}. {raised}; the robot is at the staging pose: do not drive')

            tell('DOCKING', f'dock {dock_id}: map pose, carrying the pallet')
            result = self.run_dock_action(handle, dock_id, self.t_drop_dock)
            if result is not True:
                return end(False, f'{result}. {raised}; the robot may have moved: check before moving')

            tell('LOWERING', f'lowering the forks to {lift_down:.3f} m')
            result, height = self.run_lift(handle, lift_down, self.t_rack_lift if approach is not None else None)
            if height is not None:
                state['height'] = height
            if result is not True or height is None or height > drop_release_limit(lift_down, beam):
                reason = result if result is not True else f'forks stopped at {height:.3f} m'
                return end(False, f'{reason}. The pallet may be only partly set down: do not drive away')

            self.carrying = False
            tell('EXITING', f'driving out {self.exit_distance:.3f} m, forks down')
            code, text = self.run_step(handle, 'insert_forks.py', ['--retract', f'{self.exit_distance:.3f}', '--speed', f'{self.retract_speed:.3f}'], self.t_exit,
                                       ['-p', f'odom_timeout:={self.odom_timeout}'])
            failure = stopped(code, 'exit', text)
            if failure:
                return end(False, f'{failure}. The pallet is {where}; the forks may still be under it: check before moving')
            state['carried'] = self.exit_distance
            if approach is not None:
                tell('STOWING', f'lowering the forks to {FORKS_DOWN:.3f} m before any drive')
                result, height = self.run_lift(handle, FORKS_DOWN, self.t_rack_lift)
                if height is not None:
                    state['height'] = height
                if result is not True or height is None or height > RELEASE_MAX:
                    reason = result if result is not True else f'forks at {height} m'
                    return end(False, f'{reason}. The pallet is on the rack beam and the forks are out of it but still raised')
                state['raised'] = False
            if not self.set_footprint(self.fp_rear):       # clear of the pallet: back to the empty footprint
                self.get_logger().warning('Nav2 did not confirm the empty footprint (not running, or restart it)')

            if not self.check_placement:
                tell('DONE', 'drop finished, placement not checked (drop_check_placement: false)')
                return end(True, f'dropped at {dock_id}: forks out, placement NOT checked')
            tell('CHECKING', 'is the pallet where it should be?')
            code, text = self.run_step(handle, 'check_placement.py',
                                       ['--marker', str(info['marker']), '--slot', *[f'{v:.4f}' for v in info['slot']]],
                                       self.t_check)
            failure = stopped(code, 'placement check', text)
            if failure:
                return end(False, f'{failure}. The pallet is {where} and the robot is clear of it')
            return end(True, f'dropped at {dock_id}: {last_message(text)}')

        tell('VALIDATING', f'checking dock {handle.request.dock_id}')
        try:
            info = load_dock_info(self.database, handle.request.dock_id)
        except ValueError as error:
            return end(False, str(error))
        marker, lift, dock_type = info['marker'], info['lift'], info['type']
        if info['operation'] != 'drop' and self.carrying:
            return end(False, 'pick refused: this node believes a pallet is on the forks')
        if info['pose'] is None:
            return end(False, f'dock {handle.request.dock_id!r} has no pose: cannot compute the staging pose')
        if info['operation'] == 'drop':
            return drop(info)
        problem = pick_problem(lift, info['beam_height'], self.lift_min, self.lift_max, self.fork_max)
        if problem:
            return end(False, problem)
        beam, approach = info['beam_height'], approach_height(info['beam_height'])
        if approach is not None:
            state['steps'] = STEPS_RACK
        if not self.lift_client.wait_for_server(timeout_sec=5.0):
            return end(False, 'lift supervisor not available: nothing was moved')
        marker_arg = ['--marker', str(marker)]
        problem = self.set_target_marker(marker)       # no manual `ros2 param set /aruco_node target_marker_id`
        if problem:
            return end(False, f'{problem}. Nothing was moved')
        self.get_logger().info(f'ArUco target_marker_id set to {marker}')

        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            return end(False, 'Nav2 is not available: nothing was moved')
        target = staging_pose(info['pose'], self.staging_offset)
        tell('NAVIGATING', f'to the staging pose x {target[0]:.2f}, y {target[1]:.2f}, '
                           f'yaw {math.degrees(target[2]):.0f} deg ({info["frame"]})')
        result = self.run_navigation(handle, info['frame'], target, self.t_nav)
        if result is not True:
            return end(False, f'{result}. Docking was not started')

        if approach is not None:
            tell('RAISING', f'raising the forks to {approach:.3f} m (beam {beam:.3f} m)')
            state['raised'] = True          # assume raised from here: a failed or cancelled raise may have moved them
            result, height = self.run_lift(handle, approach, self.t_rack_lift)
            if height is not None:
                state['height'] = height
            if result is not True:
                return end(False, f'{result}. The robot has not moved; the forks are not in a pallet')
            if height is None or abs(height - approach) > 0.02:
                return end(False, f'forks at {height} m, expected {approach:.3f} m. The robot has not moved')

        tell('DOCKING', f'dock_verified, marker {marker}')
        code, text = self.run_step(handle, 'dock_verified.py',
                                   ['--dock', handle.request.dock_id, *marker_arg, '--dock-type', dock_type], self.t_dock)
        failure = stopped(code, 'docking', text)
        if failure:
            return end(False, failure + '. The forks are not in the pallet')

        note = ''
        if info['reference'] and self.get_parameter('correct_pose').value:
            tell('CORRECTING', 'correcting the localisation from the surveyed pallet')
            code, text = self.run_step(handle, 'correct_pose.py',
                                       [*marker_arg, '--reference', *[f'{v:.4f}' for v in info['reference']]],
                                       self.t_correct)
            if code == 'cancelled' or code == 2:
                return end(False, 'cancelled during the localisation correction. The forks are not in the pallet')
            note = f'; {last_message(text)}'
            if code != 0:       # the pick does not need the correction: warn and go on
                self.get_logger().warning(f'localisation not corrected: {last_message(text)}')

        tell('INSERTING', 'inserting the forks')
        insert_arg = marker_arg + ['--speed', f'{self.insert_speed:.3f}'] + (['--fork-height', f'{approach:.3f}'] if approach is not None else [])
        code, text = self.run_step(handle, 'insert_forks.py', insert_arg, self.t_insert,
                                   ['-p', f'odom_timeout:={self.odom_timeout}'])
        travelled = inserted_distance(text)
        failure = stopped(code, 'insertion', text)
        if failure:
            hint = re.findall(r'--retract (\d+\.\d+)', text)
            how = (f'. Forks may be inside the pallet: pull out with insert_forks.py --retract {hint[-1]}'
                   if hint else '. Check where the forks are before moving')
            return end(False, failure + how)
        problem = retract_problem(travelled)
        if problem:
            return end(False, problem + '. Forks are inside the pallet: check before moving')
        way_out = f'insert_forks.py --retract {travelled:.3f}'

        tell('LIFTING', f'lifting to {lift:.3f} m')
        result, height = self.run_lift(handle, lift)
        if height is not None:
            state['height'] = height
        if result is not True:
            return end(False, f'{result}. Forks are inside the pallet; after lowering, pull out with {way_out}')

        self.carrying = True
        tell('CARRYING_OUT', f'pulling out {travelled:.3f} m with the pallet')
        code, text = self.run_step(handle, 'insert_forks.py', ['--retract', f'{travelled:.3f}', '--speed', f'{self.retract_speed:.3f}'], self.t_carry,
                                   ['-p', f'odom_timeout:={self.odom_timeout}'])
        failure = stopped(code, 'carry-out', text)
        if failure:
            return end(False, f'{failure}. The pallet is raised on the forks: check before moving, then {way_out}')
        state['carried'] = travelled
        if approach is not None:
            low = carry_height(lift, beam)
            tell('LOWERING', f'lowering the pallet to {low:.3f} m before any drive')
            result, height = self.run_lift(handle, low, self.t_rack_lift)
            if height is not None:
                state['height'] = height
            if result is not True or height is None or abs(height - low) > 0.02:
                return end(False, f'{result if result is not True else f"forks at {height} m, expected {low:.3f} m"}. '
                                  f'The pallet is out of the rack but still raised')
            state['raised'] = False
        tell('DONE', f'pallet lifted to {state["height"]:.3f} m and carried out {travelled:.3f} m')
        return end(True, f'picked up from {handle.request.dock_id}{note}')


def main():
    rclpy.init()
    node = DockingManager()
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
