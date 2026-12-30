#!/usr/bin/env python3
"""Checks for the MOCK hardware launch (Step 07 Phase 1). Run while
`ros2 launch lolo_controller mock.launch.py` is running.

MOCK echoes commands to states. These checks test controller configuration and
start-up only. They say nothing about real hardware or about physics.
"""
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

results = []


def check(name, ok, info=''):
    results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {info}", flush=True)


class T(Node):
    def __init__(self):
        super().__init__('mock_controller_check')
        self.odom = None
        self.js = {}
        self.create_subscription(Odometry, '/tricycle_controller/odom', self._o, 10)
        self.create_subscription(JointState, '/joint_states', self._j, 10)
        self.pub = self.create_publisher(TwistStamped, '/tricycle_controller/cmd_vel', 10)

    def _o(self, m):
        self.odom = m

    def _j(self, m):
        for n, p, v in zip(m.name, m.position, m.velocity):
            self.js[n] = (p, v)

    def spin(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, vx, wz, sec):
        end = time.time() + sec
        while time.time() < end:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.twist.linear.x = vx
            m.twist.angular.z = wz
            self.pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    n = T()
    cli = n.create_client(ListControllers, '/controller_manager/list_controllers')
    check('controller_manager reachable', cli.wait_for_service(timeout_sec=30.0))
    f = cli.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(n, f, timeout_sec=10.0)
    st = {c.name: c.state for c in f.result().controller}
    want = ['joint_state_broadcaster', 'tricycle_controller', 'fork_controller']
    check('three controllers active', all(st.get(w) == 'active' for w in want), str(st))

    n.spin(1.0)
    check('joint_states has all six joints', len(n.js) >= 6, ', '.join(sorted(n.js)))
    check('start-up: nothing moves', abs(n.js['drive_wheel_joint'][1]) < 1e-6
          and abs(n.js['mast_lift_joint'][0]) < 1e-6)

    n.spin(0.5)
    x0 = n.odom.pose.pose.position.x
    n.drive(0.3, 0.0, 3.0)
    x1 = n.odom.pose.pose.position.x
    check('drive: odometry advances', x1 - x0 > 0.2, f'dx = {x1 - x0:.3f} m in 3 s at 0.3 m/s')
    wheel_v = n.js['drive_wheel_joint'][1]
    check('drive: wheel velocity state follows command', 2.0 < wheel_v < 4.0,
          f'{wheel_v:.2f} rad/s (0.3 m/s / 0.105 m = 2.86)')

    n.spin(1.5)  # command timeout 500 ms
    check('timeout: wheel stops after commands stop', abs(n.js['drive_wheel_joint'][1]) < 0.05,
          f"{n.js['drive_wheel_joint'][1]:.3f} rad/s")

    ac = ActionClient(n, FollowJointTrajectory, '/fork_controller/follow_joint_trajectory')
    check('lift action server', ac.wait_for_server(timeout_sec=20.0))

    def goal(h, secs):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ['mast_lift_joint', 'fork_carriage_joint']
        pt = JointTrajectoryPoint(positions=[h, h], velocities=[0.0, 0.0])
        pt.time_from_start = Duration(sec=secs)
        g.trajectory.points = [pt]
        fut = ac.send_goal_async(g)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
        gh = fut.result()
        if not gh.accepted:
            return None
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(n, rf, timeout_sec=secs + 15.0)
        return rf.result().result.error_code

    code = goal(0.5, 15)  # mast limit 0.05 m/s: 0.5 m needs >= 10 s
    n.spin(0.5)
    m, c = n.js['mast_lift_joint'][0], n.js['fork_carriage_joint'][0]
    check('lift: goal 0.5 m reached by both stages', code == 0 and abs(m - 0.5) < 0.01
          and abs(c - 0.5) < 0.01, f'result {code}; mast {m:.4f}, carriage {c:.4f}')
    code = goal(0.0, 15)
    n.spin(0.5)
    m, c = n.js['mast_lift_joint'][0], n.js['fork_carriage_joint'][0]
    check('lift: back to 0', code == 0 and abs(m) < 0.01 and abs(c) < 0.01,
          f'result {code}; mast {m:.4f}, carriage {c:.4f}')
    code = goal(1.2, 30)  # clamped to 1.0 m; mast limit needs >= 20 s
    n.spin(0.5)
    m = n.js['mast_lift_joint'][0]
    check('lift: goal beyond travel stays inside limit (info)', m <= 1.0 + 1e-6,
          f'result {code}; mast {m:.4f} (travel limit 1.0)')

    n.destroy_node()
    rclpy.shutdown()
    bad = results.count(False)
    print(f'{len(results) - bad} of {len(results)} checks passed')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
