#!/usr/bin/env python3
"""Localisation gate: is AMCL sure enough of the robot's pose to place a pallet by map position? (stage D6)

Reads the latest /amcl_pose (pose covariance) and exits 0 only if the standard deviations of x, y and yaw are
at or below the limits. Exit 0 sure enough / 1 refused / 2 interrupted. Does not move anything.

    ros2 run lolo_docking localisation_gate.py --ros-args -p use_sim_time:=true -p max_xy_std:=0.05

Limits are parameters. Defaults 0.15 m and 6 deg are ESTIMATES (measured AMCL std in simulation: about 50 mm and
2.3 deg before the pick, 90 mm and 3.5 deg after the carry, the same with a right or a wrong start pose,
docs/10_DOCKING.md 10.13). So this gate only catches a LOST localisation; it cannot tell a good pose from a
wrong one. Not a safety function.
"""
import math
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

WAIT_S = 6.0


def std_values(covariance):
    """(std x [m], std y [m], std yaw [deg]) from a 6x6 row-major covariance."""
    return (math.sqrt(max(covariance[0], 0.0)), math.sqrt(max(covariance[7], 0.0)),
            math.degrees(math.sqrt(max(covariance[35], 0.0))))


def gate_problem(stds, max_xy, max_yaw_deg):
    x, y, yaw = stds
    if max(x, y) > max_xy:
        return f'position uncertainty {max(x, y) * 1000:.0f} mm is above the limit {max_xy * 1000:.0f} mm'
    if yaw > max_yaw_deg:
        return f'heading uncertainty {yaw:.2f} deg is above the limit {max_yaw_deg:.2f} deg'
    return None


class Gate(Node):
    def __init__(self):
        super().__init__('localisation_gate')
        self.max_xy = self.declare_parameter('max_xy_std', 0.15).value           # m, ESTIMATE
        self.max_yaw = self.declare_parameter('max_yaw_std_deg', 6.0).value      # deg, ESTIMATE
        self.msg = None
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))

    def on_pose(self, msg):
        self.msg = msg

    def run(self):
        end = time.monotonic() + WAIT_S
        while self.msg is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.msg is None:
            self.get_logger().error('REFUSED: no amcl_pose received')
            return False
        stds = std_values(self.msg.pose.covariance)
        problem = gate_problem(stds, self.max_xy, self.max_yaw)
        text = f'std x {stds[0] * 1000:.0f} mm, y {stds[1] * 1000:.0f} mm, yaw {stds[2]:.2f} deg'
        if problem:
            self.get_logger().error(f'REFUSED: {problem} ({text})')
            return False
        self.get_logger().info(f'LOCALISATION OK: {text}')
        return True


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = Gate()
    try:
        code = 0 if node.run() else 1
    except KeyboardInterrupt:
        code = 2
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
