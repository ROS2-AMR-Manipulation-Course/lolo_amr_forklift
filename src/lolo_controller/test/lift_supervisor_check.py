#!/usr/bin/env python3
"""Checks for the lift supervisor (Step 07 Phase 2).

MOCK mode (default): run with `mock.launch.py` plus a supervisor started with
  joint_states_topic:=/test_joint_states  (this script relays /joint_states to
  /test_joint_states and can fake a stalled carriage).
GZ mode (`--gz`): run with the Gazebo launch (lift_supervisor:=true); real states.
MOCK checks configuration and logic only. Not real hardware, not physics.
"""
import math
import sys
import time

import rclpy
from control_msgs.action import SingleJointPosition
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from lolo_interfaces.action import SetLiftHeight
from lolo_interfaces.msg import LiftStatus
from control_msgs.msg import DynamicInterfaceGroupValues, DynamicJointState, InterfaceValue
from controller_manager_msgs.srv import SwitchController
from builtin_interfaces.msg import Duration

results = []


def check(name, ok, info=''):
    results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {info}", flush=True)


class T(Node):
    def __init__(self, relay):
        super().__init__('lift_supervisor_check')
        self.js = {}
        self.state = None
        self.stall = 0.0  # fake: carriage reads this much lower
        self.relay = relay
        self.create_subscription(JointState, '/joint_states', self._j, 10)
        self.create_subscription(String, '/lift_supervisor/state', self._s, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.rpub = self.create_publisher(JointState, '/test_joint_states', 10) if relay else None
        self.ac = ActionClient(self, SingleJointPosition, '/lift_supervisor/set_height')
        self.clear = self.create_client(Trigger, '/lift_supervisor/clear_fault')
        self.fac = ActionClient(self, SetLiftHeight, '/lift_supervisor/set_fork_height')
        self.greset = self.create_client(Trigger, '/lolo_safety/reset')
        self.sim_set = self.create_client(SetBool, '/lolo_safety/sim_estop/set')
        self.gz = False
        self.status = None
        self.create_subscription(LiftStatus, '/lift_supervisor/status',
                                 lambda m: setattr(self, 'status', m), QoSProfile(
                                     depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.fb = []
        self.estop_seen = None
        self.create_subscription(DynamicJointState, '/dynamic_joint_states', self._d, 10)
        self.epub = self.create_publisher(
            DynamicInterfaceGroupValues, '/estop_test_controller/commands', 10)

    def _d(self, m):
        if 'safety' in m.joint_names:
            self.estop_seen = m.interface_values[list(m.joint_names).index('safety')].values[0]

    def set_estop(self, v, spin=True):
        """TEST ONLY: sets the MOCK state (gpio command controller) or, with --gz, the
        SIMULATED stop source (service). Never done by the supervisor."""
        if self.gz:
            fut = self.sim_set.call_async(SetBool.Request(data=bool(v)))
            self.estop_seen = float(v)
            if spin:
                self.wait(fut, 10.0)
            else:                      # timer thread: never spin there
                end = time.time() + 5.0
                while not fut.done() and time.time() < end:
                    time.sleep(0.02)
            if spin:
                self.spin(0.8)
            return
        m = DynamicInterfaceGroupValues()
        m.interface_groups = ['safety']
        m.interface_values = [InterfaceValue(interface_names=['estop_active'], values=[float(v)])]
        for _ in range(10):
            self.epub.publish(m)
            if spin:
                self.spin(0.05)
            else:
                time.sleep(0.05)  # called from a timer thread: never spin there

    def _s(self, m):
        self.state = m.data

    def _j(self, m):
        for n, p in zip(m.name, m.position):
            self.js[n] = p
        if self.relay:
            out = JointState()
            out.header = m.header
            out.name, out.position, out.velocity = list(m.name), list(m.position), list(m.velocity)
            if 'fork_carriage_joint' in out.name:
                out.position[out.name.index('fork_carriage_joint')] -= self.stall
            self.rpub.publish(out)

    def spin(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait(self, fut, sec):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=sec)
        return fut.result()

    def goal(self, h, timeout=90.0, cancel_after=None, min_duration=0.0, max_velocity=0.0):
        g = SingleJointPosition.Goal()
        g.position = float(h)
        g.min_duration = Duration(sec=int(min_duration))
        g.max_velocity = float(max_velocity)
        self.fb = []
        gh = self.wait(self.ac.send_goal_async(g, feedback_callback=lambda f: self.fb.append(
            f.feedback)), 10.0)
        if not gh.accepted:
            return None, None
        rf = gh.get_result_async()
        t0 = time.time()
        cancelled = False
        while not rf.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cancel_after and not cancelled and time.time() - t0 > cancel_after:
                gh.cancel_goal_async()
                cancelled = True
        return rf.result().status if rf.done() else 'timeout', time.time() - t0


STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


def gate_reset(n):
    """With --gate the motion gate holds a reset after a stop: a deliberate reset first"""
    if '--gate' in sys.argv:
        r = n.wait(n.greset.call_async(Trigger.Request()), 5.0)
        n.spin(0.5)
        return r
    return None


def fork_checks(n):
    """SetLiftHeight (lolo_interfaces): fork height above the floor"""
    check('fork-height action server', n.fac.wait_for_server(timeout_sec=20.0))
    for fh, label in [(0.0, 'below the lowest fork height'), (2.5, 'above the highest'),
                      (float('nan'), 'NaN')]:
        g = SetLiftHeight.Goal()
        g.fork_height = float(fh)
        gh = n.wait(n.fac.send_goal_async(g), 10.0)
        check(f'fork height: reject {label}', not gh.accepted)
    g = SetLiftHeight.Goal()
    g.fork_height = 0.445          # 0.045 + 2 x 0.2
    fbs = []
    gh = n.wait(n.fac.send_goal_async(g, feedback_callback=lambda f: fbs.append(f.feedback)), 10.0)
    ok = gh.accepted
    res = n.wait(gh.get_result_async(), 60.0) if ok else None
    n.spin(0.5)
    m, c = n.js['mast_lift_joint'], n.js['fork_carriage_joint']
    check('fork height 0.445 m reached (stages 0.2 m)', ok and res.status == 4
          and res.result.success and abs(m - 0.2) < 0.01 and abs(c - 0.2) < 0.01
          and abs(res.result.final_fork_height - 0.445) < 0.01,
          f'{res.result.message if res else "rejected"}; mast {m:.4f}, carriage {c:.4f}; '
          f'final {res.result.final_fork_height:.4f} m' if res else 'rejected')
    check('fork height feedback', len(fbs) > 3 and fbs[-1].state in ('MOVING', 'IDLE'),
          f'{len(fbs)} messages')
    st = n.status
    check('LiftStatus published: IDLE, fork height 0.445 m', st is not None
          and st.state == LiftStatus.STATE_IDLE and abs(st.fork_height - 0.445) < 0.01,
          f'state {getattr(st, "state", None)}, fork {getattr(st, "fork_height", None):.4f}')
    g = SetLiftHeight.Goal()
    g.fork_height = 0.045
    gh = n.wait(n.fac.send_goal_async(g), 10.0)
    res = n.wait(gh.get_result_async(), 60.0)
    check('fork height back to 0.045 m', res.status == 4 and res.result.success
          and n.js['mast_lift_joint'] < 0.01, res.result.message)


def estop_checks(n):
    """Emergency stop (MOCK, read only for the supervisor). Needs mock.launch.py
    estop_test:=true and the supervisor with -p estop_enabled:=true."""
    n.spin(1.0)
    check('estop: state is readable and inactive', n.estop_seen == 0.0, str(n.estop_seen))
    n.set_estop(1.0)
    n.spin(1.0)
    check('estop active while idle: FAULT, never cleared by the supervisor',
          str(n.state).startswith('FAULT') and 'emergency stop' in str(n.state)
          and n.estop_seen == 1.0, f'state {n.state}; estop {n.estop_seen}')
    st, _ = n.goal(0.1)
    check('estop active: goal refused', st is None)
    r = n.wait(n.clear.call_async(Trigger.Request()), 5.0)
    check('estop active: clear refused', not r.success, r.message)
    n.set_estop(0.0)
    n.spin(1.0)
    check('estop released: still FAULT (no automatic restart)', str(n.state).startswith('FAULT'),
          str(n.state))
    st, _ = n.goal(0.1)
    check('released but not cleared: goal refused', st is None)
    gate_reset(n)
    r = n.wait(n.clear.call_async(Trigger.Request()), 5.0)
    check('released: deliberate clear works', r.success and n.state == 'IDLE', f'{r.message}; {n.state}')
    # stop during a move
    import threading
    threading.Timer(4.0, lambda: n.set_estop(1.0, spin=False)).start()
    st, dt = n.goal(0.6)
    n.spin(1.0)
    m1 = n.js['mast_lift_joint']
    n.spin(3.0)
    m2 = n.js['mast_lift_joint']
    check('estop during a move: goal aborted, FAULT, holds', STATUS.get(st) == 'ABORTED'
          and 'emergency stop' in str(n.state) and abs(m2 - m1) < 0.003 and m1 < 0.55,
          f'{STATUS.get(st, st)}; {n.state}; mast {m1:.4f} then {m2:.4f}')
    check('supervisor never wrote the stop', n.estop_seen == 1.0, str(n.estop_seen))
    n.set_estop(0.0)
    n.spin(1.0)
    gate_reset(n)
    r = n.wait(n.clear.call_async(Trigger.Request()), 5.0)
    check('cleared after release', r.success, r.message)
    st, _ = n.goal(0.0)
    check('lowering works after the stop', STATUS.get(st) == 'SUCCEEDED'
          and n.js['mast_lift_joint'] < 0.01, f'{STATUS.get(st, st)}; mast {n.js["mast_lift_joint"]:.4f}')
    if n.gz:
        return   # state loss needs the mock broadcaster switch; Gazebo re-activation is avoided
    # state lost: the broadcaster stops publishing -> counts as active
    sw = n.create_client(SwitchController, '/controller_manager/switch_controller')
    sw.wait_for_service(timeout_sec=10.0)
    q = SwitchController.Request()
    q.deactivate_controllers = ['joint_state_broadcaster']
    q.strictness = SwitchController.Request.BEST_EFFORT
    n.wait(sw.call_async(q), 20.0)
    n.spin(2.5)
    check('estop state lost: counts as active (fail-safe)',
          'emergency stop state lost' in str(n.state), str(n.state))
    q = SwitchController.Request()
    q.activate_controllers = ['joint_state_broadcaster']
    q.strictness = SwitchController.Request.BEST_EFFORT
    n.wait(sw.call_async(q), 20.0)
    n.spin(2.0)
    gate_reset(n)
    r = n.wait(n.clear.call_async(Trigger.Request()), 5.0)
    check('state back: deliberate clear works', r.success, r.message)


def main():
    gz = '--gz' in sys.argv
    rclpy.init()
    n = T(relay=not gz)
    n.gz = gz
    if gz:
        n.estop_seen = 0.0   # tracks what the test set (Gazebo has no raw gpio)
    check('action server', n.ac.wait_for_server(timeout_sec=30.0))
    n.spin(1.0)
    check('state starts IDLE', n.state == 'IDLE', str(n.state))
    check('joint states', 'mast_lift_joint' in n.js and 'fork_carriage_joint' in n.js)

    # rejections (no movement)
    for h, label in [(1.2, 'above travel'), (-0.1, 'below travel'), (float('nan'), 'NaN')]:
        st, _ = n.goal(h)
        check(f'reject {label}', st is None, 'goal not accepted' if st is None else f'status {st}')

    # normal goal and speed rule
    t_exp = max(1.875 * 0.3 / 0.04, 2.0)
    st, dt = n.goal(0.3)
    n.spin(0.5)
    m, c = n.js['mast_lift_joint'], n.js['fork_carriage_joint']
    check('goal 0.3 m succeeds, stages equal', STATUS.get(st) == 'SUCCEEDED'
          and abs(m - 0.3) < 0.01 and abs(c - 0.3) < 0.01 and abs(m - c) < 0.005,
          f'{STATUS.get(st, st)} in {dt or 0:.1f} s (rule {t_exp:.1f} s); mast {m:.4f}, '
          f'carriage {c:.4f}')
    check('goal time follows the speed rule', abs(dt - t_exp) < 6.0, f'{dt:.1f} s vs {t_exp:.1f} s')
    check('feedback received', len(n.fb) > 5, f'{len(n.fb)} messages; last error '
          f'{n.fb[-1].error:.4f} m' if n.fb else '')
    check('state back to IDLE', n.state == 'IDLE', str(n.state))

    # slower request is honoured, faster request is not
    st, dt = n.goal(0.35, max_velocity=0.1)  # faster than limit: limit stays
    check('max_velocity above the limit does not speed up', dt > 1.875 * 0.05 / 0.04 - 1.0,
          f'0.05 m took {dt:.1f} s')

    # cancel
    st, dt = n.goal(0.0, cancel_after=3.0)
    n.spin(1.0)
    m1 = n.js['mast_lift_joint']
    n.spin(2.0)
    m2 = n.js['mast_lift_joint']
    check('cancel stops and holds', STATUS.get(st) == 'CANCELED' and abs(m2 - m1) < 0.003
          and n.state == 'IDLE', f'{STATUS.get(st, st)}; mast {m1:.4f} then {m2:.4f}; state {n.state}')

    fork_checks(n)

    if not gz:
        # stalled stage (faked): carriage reading falls behind
        n.stall = 0.0
        import threading
        threading.Timer(4.0, lambda: setattr(n, 'stall', 0.05)).start()
        st, dt = n.goal(0.9)
        n.spin(1.0)
        check('stalled stage: goal aborted, FAULT, holds', STATUS.get(st) == 'ABORTED'
              and str(n.state).startswith('FAULT'), f'{STATUS.get(st, st)}; state {n.state}')
        m1 = n.js['mast_lift_joint']
        n.spin(3.0)
        check('fault: stays where it stopped', abs(n.js['mast_lift_joint'] - m1) < 0.003,
              f'mast {m1:.4f}')
        st, _ = n.goal(0.0)
        check('fault: new goal refused', st is None)
        r = n.wait(n.clear.call_async(Trigger.Request()), 5.0)
        check('clear while stall persists: allowed (states fresh)', r.success, r.message)
        st, _ = n.goal(0.95)
        check('stages differ: raising refused', st is None)
        n.stall = 0.0
        n.spin(1.0)
        st, dt = n.goal(0.0)
        check('after fault cleared, lowering works', STATUS.get(st) == 'SUCCEEDED'
              and n.js['mast_lift_joint'] < 0.01, f'{STATUS.get(st, st)}; mast '
              f'{n.js["mast_lift_joint"]:.4f}')
        r = n.wait(n.clear.call_async(Trigger.Request()), 5.0)
        check('clear without fault refused', not r.success, r.message)

    if '--estop' in sys.argv:
        estop_checks(n)

    n.destroy_node()
    rclpy.shutdown()
    bad = results.count(False)
    print(f'{len(results) - bad} of {len(results)} checks passed')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
