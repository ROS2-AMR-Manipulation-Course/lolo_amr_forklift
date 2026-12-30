#!/usr/bin/env python3
"""LOLO lift supervisor (Step 07 Phase 2).

One command for the two lift stages. It sends the SAME position to
mast_lift_joint and fork_carriage_joint through fork_controller
(joint_trajectory_controller), checks travel limits, speed and stage
coordination, and holds on a fault.

Action  /lift_supervisor/set_height       control_msgs/action/SingleJointPosition
        position = height of EACH stage [m] (fork tine top = 0.045 m + 2 x position)
Action  /lift_supervisor/set_fork_height  lolo_interfaces/action/SetLiftHeight
        fork_height = tine top above the floor [m] (PROVISIONAL conversion, see above)
Topic   /lift_supervisor/state        std_msgs/String, latched: IDLE | MOVING | FAULT: reason
Topic   /lift_supervisor/status       lolo_interfaces/msg/LiftStatus, latched, 5 Hz
Input   safety_state_enabled: lolo_interfaces/SafetyState from lolo_safety (preferred).
        If motion is not allowed (stop active, unknown, stale, or reset required) goals are
        refused and a running goal is cancelled (hold, FAULT).
Input   emergency-stop state (optional, estop_enabled): read-only gpio interface
        safety/estop_active from /dynamic_joint_states. While it is active, or
        unknown, goals are refused and a running goal is cancelled (hold, FAULT).
        This node NEVER clears or writes the emergency stop; clearing a FAULT
        after the stop is released is a separate, deliberate request.
Service /lift_supervisor/clear_fault  std_srvs/Trigger

This is NOT an overload protection and NOT a safety function. A fault does not
lower the forks. fork_controller can still be commanded directly (bypass).
Limits come from config/lift_supervisor.yaml and are ESTIMATED.
"""
import math
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, SingleJointPosition
from control_msgs.msg import DynamicJointState
from lolo_interfaces.action import SetLiftHeight
from lolo_interfaces.msg import LiftStatus, SafetyState
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

IDLE, MOVING = 'IDLE', 'MOVING'


class LiftSupervisor(Node):
    def __init__(self):
        super().__init__('lift_supervisor')
        self.stages = list(self.declare_parameter(
            'stage_joints', ['mast_lift_joint', 'fork_carriage_joint']).value)
        self.min_pos = self.declare_parameter('min_position', 0.0).value
        self.max_pos = self.declare_parameter('max_position', 1.0).value
        self.peak_speed = self.declare_parameter('max_speed', 0.04).value
        self.profile_factor = self.declare_parameter('profile_factor', 1.875).value
        self.min_duration = self.declare_parameter('min_duration', 2.0).value
        self.max_diff = self.declare_parameter('max_stage_difference', 0.02).value
        self.state_timeout = self.declare_parameter('joint_state_timeout', 0.5).value
        jtc = self.declare_parameter(
            'trajectory_action', 'fork_controller/follow_joint_trajectory').value
        js_topic = self.declare_parameter('joint_states_topic', 'joint_states').value
        self.estop_enabled = self.declare_parameter('estop_enabled', False).value
        self.estop_joint = self.declare_parameter('estop_joint', 'safety').value
        self.estop_iface = self.declare_parameter('estop_interface', 'estop_active').value
        self.estop_timeout = self.declare_parameter('estop_state_timeout', 1.0).value
        self.safety_enabled = self.declare_parameter('safety_state_enabled', False).value
        self.fork_offset = self.declare_parameter('fork_height_offset', 0.045).value  # PROVISIONAL
        self.safety = None        # last SafetyState
        self.safety_stamp = None
        self.estop_value = None   # None = never received
        self.estop_stamp = None

        cb = ReentrantCallbackGroup()
        self.pos = {}
        self.vel = {}
        self.stamp = None
        self.create_subscription(JointState, js_topic, self._on_js, 10, callback_group=cb)
        if self.estop_enabled:
            self.create_subscription(DynamicJointState, 'dynamic_joint_states', self._on_estop,
                                     10, callback_group=cb)
            self.create_timer(0.1, self._estop_watch, callback_group=cb)
        if self.safety_enabled:
            self.create_subscription(
                SafetyState, self.declare_parameter(
                    'safety_state_topic', 'lolo_safety/state').value,
                self._on_safety, 10, callback_group=cb)
            self.create_timer(0.1, self._estop_watch, callback_group=cb)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, 'lift_supervisor/state', latched)
        self.status_pub = self.create_publisher(LiftStatus, 'lift_supervisor/status', latched)
        self.create_timer(0.2, self._publish_status, callback_group=cb)
        self.fork_server = ActionServer(
            self, SetLiftHeight, 'lift_supervisor/set_fork_height',
            execute_callback=self._execute_fork, goal_callback=self._on_fork_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.client = ActionClient(self, FollowJointTrajectory, jtc, callback_group=cb)
        self.server = ActionServer(
            self, SingleJointPosition, 'lift_supervisor/set_height',
            execute_callback=self._execute, goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.create_service(Trigger, 'lift_supervisor/clear_fault', self._clear,
                            callback_group=cb)
        self.state = IDLE
        self.fault = ''
        self._publish_state()
        self.get_logger().info(
            f'lift supervisor ready: stages {self.stages}, travel {self.min_pos} to '
            f'{self.max_pos} m, peak speed {self.peak_speed} m/s (ESTIMATED), stage '
            f'difference limit {self.max_diff} m (ESTIMATED)')

    # ---- state ----
    def _publish_state(self):
        text = self.state if self.state != 'FAULT' else f'FAULT: {self.fault}'
        self.state_pub.publish(String(data=text))

    def _set(self, state, reason=''):
        self.state, self.fault = state, reason
        self._publish_state()
        if state == 'FAULT':
            self.get_logger().error(f'FAULT: {reason}. Holding; forks are not lowered.')

    def _on_js(self, msg):
        for n, p, v in zip(msg.name, msg.position, msg.velocity if msg.velocity else
                           [0.0] * len(msg.name)):
            if n in self.stages:
                self.pos[n], self.vel[n] = p, v
        if all(s in self.pos for s in self.stages):
            self.stamp = self.get_clock().now()

    # ---- emergency stop (read only) ----
    def _on_estop(self, msg):
        for i, name in enumerate(msg.joint_names):
            if name == self.estop_joint:
                iv = msg.interface_values[i]
                if self.estop_iface in iv.interface_names:
                    self.estop_value = iv.values[iv.interface_names.index(self.estop_iface)]
                    self.estop_stamp = self.get_clock().now()

    def _on_safety(self, msg):
        self.safety, self.safety_stamp = msg, self.get_clock().now()

    def _stop_event(self):
        """A real stop event (not just 'not known yet at start-up'): the stop was seen
        active, or the state was lost after it had been known, or the gate asks for a reset"""
        sf = self.safety
        if self.safety_enabled and sf is not None and (
                sf.reset_required or (sf.estop_active and sf.state_valid)):
            return True
        return self.estop_enabled and self.estop_value is not None

    def _estop_state(self):
        """'' when motion is allowed, else the reason to stop. Unknown or stale state
        counts as active (fail-safe). Reads only; never writes the stop."""
        why = ''
        if self.safety_enabled:
            if self.safety is None:
                why = 'emergency stop state unknown'
            elif (self.get_clock().now() - self.safety_stamp).nanoseconds * 1e-9 > \
                    self.estop_timeout:
                why = 'emergency stop state lost'
            elif not self.safety.motion_allowed:
                why = self.safety.reason or 'emergency stop: motion not allowed'
        if not why and self.estop_enabled:
            if self.estop_value is None:
                why = 'emergency stop state unknown'
            elif (self.get_clock().now() - self.estop_stamp).nanoseconds * 1e-9 > \
                    self.estop_timeout:
                why = 'emergency stop state lost'
            elif self.estop_value > 0.5:
                why = 'emergency stop active'
        return why

    def _estop_watch(self):
        why = self._estop_state()
        if why and self.state == IDLE and self._stop_event():
            self._set('FAULT', why)   # a FAULT must be cleared on purpose after the release

    def _states_ok(self):
        if self.stamp is None:
            return False
        return (self.get_clock().now() - self.stamp).nanoseconds * 1e-9 < self.state_timeout

    def _diff(self):
        p = [self.pos[s] for s in self.stages]
        return max(p) - min(p)

    def _mean(self, d):
        return sum(d[s] for s in self.stages) / len(self.stages)

    # ---- goal handling ----
    def _reject_reason(self, h):
        if self._estop_state():
            return self._estop_state()
        if self.state == 'FAULT':
            return f'in FAULT ({self.fault}); clear the fault first'
        if self.state == MOVING:
            return 'already moving'
        if not math.isfinite(h) or h < self.min_pos or h > self.max_pos:
            return f'stage height {h} is outside {self.min_pos} to {self.max_pos} m'
        if not self._states_ok():
            return 'no fresh joint states'
        if not self.client.server_is_ready():
            return 'fork_controller action server is not available'
        if self._diff() > self.max_diff and h > min(self.pos[s] for s in self.stages):
            # Stages differ (for example after a stall): only LOWERING is allowed,
            # so the forks can always be brought down through the supervisor
            return f'stages differ by {self._diff():.4f} m now; only lowering is allowed'
        return ''

    def _decide(self, h):
        why = self._reject_reason(h)
        if why:
            self.get_logger().warn(f'goal rejected: {why}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_goal(self, goal):
        return self._decide(goal.position)

    def _stage_height(self, fork_height):
        """fork tine top = offset + mast + carriage, equal stages (PROVISIONAL)"""
        return (fork_height - self.fork_offset) / len(self.stages)

    def _fork_height(self):
        return self.fork_offset + sum(self.pos[s] for s in self.stages)

    def _on_fork_goal(self, goal):
        return self._decide(self._stage_height(goal.fork_height))

    def _publish_status(self):
        m = LiftStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state = {IDLE: LiftStatus.STATE_IDLE, MOVING: LiftStatus.STATE_MOVING}.get(
            self.state, LiftStatus.STATE_FAULT)
        m.reason = self.fault
        if all(s in self.pos for s in self.stages):
            m.mast_position, m.carriage_position = (self.pos[self.stages[0]],
                                                    self.pos[self.stages[1]])
            m.stage_difference = self._diff()
            m.fork_height = self._fork_height()
        self.status_pub.publish(m)

    def _duration(self, max_velocity, min_duration, distance):
        speed = self.peak_speed
        if max_velocity > 0.0:
            speed = min(speed, max_velocity)
        return max(self.profile_factor * distance / speed, self.min_duration, min_duration)

    def _run_move(self, h, max_velocity, min_duration, gh, feedback):
        """Moves both stages to stage height h. Returns ('ok'|'canceled'|'fault', reason).
        feedback(position, velocity, error) is called while moving."""
        start = self._mean(self.pos)
        t = self._duration(max_velocity, min_duration, abs(h - start))
        traj = FollowJointTrajectory.Goal()
        traj.trajectory.joint_names = list(self.stages)
        pt = JointTrajectoryPoint(positions=[h] * len(self.stages),
                                  velocities=[0.0] * len(self.stages))
        pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))
        traj.trajectory.points = [pt]
        start_diff = self._diff()
        limit = max(self.max_diff, start_diff + self.max_diff)  # only NEW divergence faults
        self._set(MOVING)
        self.get_logger().info(f'goal {h:.4f} m from {start:.4f} m in {t:.1f} s')
        send = self.client.send_goal_async(traj)
        while not send.done():
            time.sleep(0.02)
        jgh = send.result()
        if not jgh.accepted:
            self._set('FAULT', 'fork_controller rejected the goal')
            return 'fault', self.fault
        res = jgh.get_result_async()
        reason = ''
        cancelled = False
        while not res.done():
            if gh.is_cancel_requested:
                cancelled = True
                break
            if self._estop_state():
                reason = self._estop_state()
            elif not self._states_ok():
                reason = 'joint states lost'
            elif self._diff() > limit:
                reason = f'stage difference {self._diff():.4f} m exceeds {limit:.4f} m'
            if reason:
                break
            feedback(self._mean(self.pos), self._mean(self.vel), h - self._mean(self.pos))
            time.sleep(0.05)
        if cancelled or reason:
            jgh.cancel_goal_async()
            time.sleep(0.3)  # fork_controller holds the position it has now
            if cancelled:
                self._set(IDLE)
                return 'canceled', ''
            self._set('FAULT', reason)
            return 'fault', reason
        code = res.result().result.error_code
        if code != 0:
            reason = (f'fork_controller aborted the goal (error code {code}): '
                      f'{res.result().result.error_string or "a stage did not follow"}')
            self._set('FAULT', reason)
            return 'fault', reason
        if self._diff() > limit:
            reason = f'stage difference {self._diff():.4f} m at the goal'
            self._set('FAULT', reason)
            return 'fault', reason
        self._set(IDLE)
        return 'ok', ''

    def _execute(self, gh):
        def fb(position, velocity, error):
            m = SingleJointPosition.Feedback()
            m.header.stamp = self.get_clock().now().to_msg()
            m.position, m.velocity, m.error = position, velocity, error
            gh.publish_feedback(m)
        r = gh.request
        out, _ = self._run_move(r.position, r.max_velocity,
                                r.min_duration.sec + r.min_duration.nanosec * 1e-9, gh, fb)
        {'ok': gh.succeed, 'canceled': gh.canceled, 'fault': gh.abort}[out]()
        return SingleJointPosition.Result()

    def _execute_fork(self, gh):
        def fb(position, velocity, error):
            m = SetLiftHeight.Feedback()
            m.mast_position, m.carriage_position = (self.pos[self.stages[0]],
                                                    self.pos[self.stages[1]])
            m.stage_difference = self._diff()
            m.fork_height = self._fork_height()
            m.state = self.state
            gh.publish_feedback(m)
        r = gh.request
        out, reason = self._run_move(self._stage_height(r.fork_height), r.max_speed, 0.0, gh, fb)
        {'ok': gh.succeed, 'canceled': gh.canceled, 'fault': gh.abort}[out]()
        res = SetLiftHeight.Result()
        res.success = out == 'ok'
        res.message = {'ok': 'goal reached', 'canceled': 'canceled'}.get(out, reason)
        res.final_fork_height = self._fork_height()
        return res

    def _clear(self, _req, resp):
        if self.state != 'FAULT':
            resp.success, resp.message = False, f'no fault (state {self.state})'
        elif self._estop_state():
            resp.success, resp.message = False, f'{self._estop_state()}; not cleared'
        elif not self._states_ok():
            resp.success, resp.message = False, 'joint states are not fresh'
        else:
            self._set(IDLE)
            resp.success, resp.message = True, 'fault cleared; forks stay where they are'
            self.get_logger().info(resp.message)
        return resp


def main():
    rclpy.init()
    node = LiftSupervisor()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
