#!/usr/bin/env python3
"""Motion gate checks (Step 07 Phase 4). NOT a safety test of any real device.

MOCK (default): mock.launch.py estop_test:=true + motion_gate (estop_source:=mock).
Gazebo (--sim): robot_sim.launch.py with the gate and the SIMULATED stop source
  (estop_source:=sim sim_estop:=true). Add --gated when the drive controller input is
  remapped behind the gate (safety_gate:=true): then direct commands must have no effect.
Observations are made at the wheel (/joint_states) and on /lolo_safety/state.
"""
import sys
import time

import rclpy
from control_msgs.msg import DynamicInterfaceGroupValues, DynamicJointState, InterfaceValue
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import TwistStamped
from lolo_interfaces.msg import SafetyState
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger

results = []


def check(name, ok, info=''):
    results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {info}", flush=True)


class T(Node):
    def __init__(self, sim):
        super().__init__('motion_gate_check', parameter_overrides=[
            Parameter('use_sim_time', value=sim)])
        self.sim = sim
        self.wheel = 0.0
        self.state = None
        self.raw = None
        self.create_subscription(JointState, '/joint_states', self._j, 50)
        self.create_subscription(SafetyState, '/lolo_safety/state', self._s, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(DynamicJointState, '/dynamic_joint_states', self._d, 10)
        self.cmd_in = self.create_publisher(TwistStamped, '/lolo_safety/cmd_vel_in', 10)
        self.cmd_direct = self.create_publisher(TwistStamped, '/tricycle_controller/cmd_vel', 10)
        self.epub = self.create_publisher(
            DynamicInterfaceGroupValues, '/estop_test_controller/commands', 10)
        self.reset = self.create_client(Trigger, '/lolo_safety/reset')
        self.sim_set = self.create_client(SetBool, '/lolo_safety/sim_estop/set')
        self.sw = self.create_client(SwitchController, '/controller_manager/switch_controller')

    def _j(self, m):
        if 'drive_wheel_joint' in m.name:
            self.wheel = m.velocity[m.name.index('drive_wheel_joint')]

    def _s(self, m):
        self.state = m

    def _d(self, m):
        if 'safety' in m.joint_names:
            self.raw = m.interface_values[list(m.joint_names).index('safety')].values[0]

    def spin(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, v, sec, pub=None, track=False):
        """publish at 20 Hz; returns the largest |wheel velocity| seen"""
        pub = pub or self.cmd_in
        peak = 0.0
        end = time.time() + sec
        while time.time() < end:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.twist.linear.x = v
            pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.05)
            peak = max(peak, abs(self.wheel))
        return peak

    def call(self, cli, req, sec=10.0):
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=sec)
        return f.result()

    def set_estop(self, v):
        """TEST ONLY: mock (gpio command controller) or simulated source (service)"""
        if self.sim:
            self.call(self.sim_set, SetBool.Request(data=bool(v)))
        else:
            m = DynamicInterfaceGroupValues()
            m.interface_groups = ['safety']
            m.interface_values = [InterfaceValue(interface_names=['estop_active'],
                                                 values=[float(v)])]
            for _ in range(10):
                self.epub.publish(m)
                self.spin(0.05)
        self.spin(0.8)


def main():
    sim = '--sim' in sys.argv
    gated = '--gated' in sys.argv
    rclpy.init()
    n = T(sim)
    want_source = SafetyState.SOURCE_SIM if sim else SafetyState.SOURCE_MOCK
    n.spin(2.0)
    s = n.state
    check('state published, source labelled', s is not None and s.source == want_source,
          f'source {getattr(s, "source", None)} (1 = MOCK, 2 = SIM)')
    check('released at start: motion allowed', s is not None and s.state_valid
          and not s.estop_active and s.motion_allowed and not s.reset_required,
          f'valid {s.state_valid}, active {s.estop_active}, allowed {s.motion_allowed}')

    peak = n.drive(0.3, 3.0)
    check('command passes while allowed', peak > 2.0, f'wheel peak {peak:.2f} rad/s (0.3 m/s = 2.86)')
    n.spin(3.0)
    check('input stops: wheel stops (timeout, zero sent)', abs(n.wheel) < 0.05, f'{n.wheel:.3f} rad/s')

    if gated:
        peak = n.drive(0.3, 2.0, pub=n.cmd_direct)
        check('gated: a direct command to the drive controller has no effect', peak < 0.05,
              f'wheel peak {peak:.3f} rad/s')

    n.set_estop(1.0)
    s = n.state
    check('stop active: state shows it, motion blocked, reset required',
          s.estop_active and not s.motion_allowed and s.reset_required and 'active' in s.reason,
          f'{s.reason}')
    peak = n.drive(0.3, 3.0)
    check('stop active: commands give no motion', peak < 0.05, f'wheel peak {peak:.3f} rad/s')
    r = n.call(n.reset, Trigger.Request())
    check('stop active: reset refused', not r.success, r.message)

    n.set_estop(0.0)
    s = n.state
    check('stop released: still blocked, reset required (no automatic restart)',
          not s.estop_active and not s.motion_allowed and s.reset_required, s.reason)
    peak = n.drive(0.3, 2.0)
    check('released but not reset: commands give no motion', peak < 0.05, f'{peak:.3f} rad/s')
    r = n.call(n.reset, Trigger.Request())
    n.spin(0.5)
    s = n.state
    check('deliberate reset works, motion allowed', r.success and s.motion_allowed, r.message)
    peak = n.drive(0.3, 3.0)
    check('after reset: command passes again', peak > 2.0, f'wheel peak {peak:.2f} rad/s')
    n.spin(3.0)
    r = n.call(n.reset, Trigger.Request())
    check('reset without need refused', not r.success, r.message)

    if not sim:
        # state lost: the broadcaster stops publishing -> counts as active
        q = SwitchController.Request()
        q.deactivate_controllers = ['joint_state_broadcaster']
        q.strictness = SwitchController.Request.BEST_EFFORT
        n.sw.wait_for_service(timeout_sec=10.0)
        n.call(n.sw, q, 20.0)
        n.spin(2.5)
        s = n.state
        check('state lost: counts as active, motion blocked', not s.state_valid
              and not s.motion_allowed and 'lost' in s.reason, s.reason)
        q = SwitchController.Request()
        q.activate_controllers = ['joint_state_broadcaster']
        q.strictness = SwitchController.Request.BEST_EFFORT
        n.call(n.sw, q, 20.0)
        n.spin(2.0)
        s = n.state
        check('state back: still blocked until reset', s.state_valid and not s.motion_allowed
              and s.reset_required, s.reason)
        r = n.call(n.reset, Trigger.Request())
        check('reset after state loss works', r.success, r.message)
        check('gate never wrote the stop signal', n.raw == 0.0, f'raw value {n.raw}')

    n.destroy_node()
    rclpy.shutdown()
    bad = results.count(False)
    print(f'{len(results) - bad} of {len(results)} checks passed')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
