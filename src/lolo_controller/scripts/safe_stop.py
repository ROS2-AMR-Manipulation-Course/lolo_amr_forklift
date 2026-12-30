#!/usr/bin/env python3
"""Safe stop and shutdown helper for the LOLO controllers (Step 07 Phase 3).

Order: (1) send a zero drive command until the drive wheel has stopped,
(2) refuse to continue while the lift supervisor reports MOVING (unless --force),
(3) deactivate the controllers: tricycle_controller, fork_controller,
joint_state_broadcaster. Use --stop-only to stop without deactivating.

KNOWN ISSUE: in Gazebo, re-activating tricycle_controller afterwards crashes the
simulation (segmentation fault in TricycleController::update; ros2_controllers 4.42.1,
gz_ros2_control 1.2.20; root cause not isolated). Restart the simulation instead.
With mock hardware, re-activation works.

This is a software shutdown procedure for tests and simulation. It is NOT an
emergency stop and NOT a safety function. Real hardware needs a defined brake or
hold at power-down: UNKNOWN.
"""
import argparse
import sys
import time

import rclpy
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

ORDER = ['tricycle_controller', 'fork_controller', 'joint_state_broadcaster']


class Stopper(Node):
    def __init__(self, sim):
        super().__init__('safe_stop', parameter_overrides=[Parameter('use_sim_time', value=sim)])
        self.wheel = None
        self.lift = None
        self.create_subscription(JointState, 'joint_states', self._js, 10)
        self.create_subscription(String, 'lift_supervisor/state', self._ls, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub = self.create_publisher(TwistStamped, 'tricycle_controller/cmd_vel', 10)

    def _js(self, m):
        if 'drive_wheel_joint' in m.name and m.velocity:
            self.wheel = m.velocity[m.name.index('drive_wheel_joint')]

    def _ls(self, m):
        self.lift = m.data

    def spin(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--sim', action='store_true', help='use simulation time (Gazebo)')
    ap.add_argument('--stop-only', action='store_true', help='stop the wheel, do not deactivate')
    ap.add_argument('--force', action='store_true', help='deactivate even if the lift is moving')
    ap.add_argument('--timeout', type=float, default=20.0, help='seconds to wait for the wheel')
    a = ap.parse_args()
    rclpy.init()
    n = Stopper(a.sim)
    n.spin(1.0)
    if n.wheel is None:
        print('FAIL: no /joint_states')
        sys.exit(2)
    # 1. zero command until the wheel has stopped
    t0, quiet = time.time(), None
    while time.time() - t0 < a.timeout:
        m = TwistStamped()
        m.header.stamp = n.get_clock().now().to_msg()
        n.pub.publish(m)
        n.spin(0.05)
        if abs(n.wheel) < 0.02:
            quiet = quiet or time.time()
            if time.time() - quiet > 0.5:
                break
        else:
            quiet = None
    else:
        print(f'FAIL: wheel still turning ({n.wheel:.3f} rad/s) after {a.timeout} s')
        sys.exit(3)
    print(f'drive wheel stopped ({n.wheel:.4f} rad/s)')
    if a.stop_only:
        sys.exit(0)
    # 2. lift
    if n.lift == 'MOVING' and not a.force:
        print('FAIL: lift is MOVING; wait, or use --force. Controllers not deactivated')
        sys.exit(4)
    # 3. deactivate
    cli = n.create_client(SwitchController, 'controller_manager/switch_controller')
    if not cli.wait_for_service(timeout_sec=10.0):
        print('FAIL: controller_manager not available')
        sys.exit(5)
    req = SwitchController.Request()
    req.deactivate_controllers = ORDER
    req.strictness = SwitchController.Request.BEST_EFFORT
    f = cli.call_async(req)
    rclpy.spin_until_future_complete(n, f, timeout_sec=30.0)
    ok = f.result() is not None and f.result().ok
    print('controllers deactivated' if ok else 'FAIL: deactivation was not accepted')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 6)


if __name__ == '__main__':
    main()
