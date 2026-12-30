#!/usr/bin/env python3
"""Step 09 odometry and EKF check. SIMULATION ONLY: it drives the robot.

Needs a running  ros2 launch lolo_gazebo robot_sim.launch.py ekf:=true  (and the same
ROS_DOMAIN_ID and GZ_PARTITION in this terminal). Ground truth is the Gazebo pose of the
model 'lolo' (/world/<world>/dynamic_pose/info), never the odometry.

  python3 ekf_check.py <world> [--robot-id lolo_01] [--cmd-topic T] [--tests stationary,straight,arc,pivot]

--robot-id (Phase 5, multi-robot): topics /<id>/..., frames <id>/odom and <id>/base_footprint, truth
from the Gazebo model <id>. Without it nothing changes.

--cmd-topic: /tricycle_controller/cmd_vel (default, needs safety_gate:=false) or
             /lolo_safety/cmd_vel_in (safety_gate:=true).
Every number printed is MEASURED in this run. The script claims no accuracy.
"""
import argparse
import math
import statistics
import sys

import rclpy
from geometry_msgs.msg import TwistStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

EKF_HZ = 50.0   # config/ekf.yaml frequency


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Check(Node):
    def __init__(self, world, cmd_topic, rid=''):
        super().__init__('ekf_check', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.rid, self.m = rid, (rid or 'lolo')
        ns = f'/{rid}' if rid else ''
        self.fp = f'{rid}/' if rid else ''
        self.ns = ns
        self.truth = None
        self.raw = None
        self.filt = None
        self.gyro = []
        self.cov = None
        self.tf_count = 0
        self.tf_count_on = False
        self.cmd = self.create_publisher(TwistStamped, cmd_topic, 10)
        self.create_subscription(Odometry, f'{ns}/tricycle_controller/odom', self.on_raw, 20)
        self.create_subscription(Odometry, f'{ns}/odom', self.on_filt, 20)
        self.create_subscription(Imu, f'{ns}/imu/data_cov', self.on_imu, 50)
        self.create_subscription(TFMessage, f'{ns}/tf', self.on_tf, 100)
        self.gz = GzNode()
        assert self.gz.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self.on_pose)

    def on_pose(self, m):
        for p in m.pose:
            if p.name == self.m:
                self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))
                return

    @staticmethod
    def pose2d(m):
        p = m.pose.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_raw(self, m):
        self.raw = self.pose2d(m)

    def on_filt(self, m):
        self.filt = self.pose2d(m)

    def on_imu(self, m):
        self.gyro.append(m.angular_velocity.z)
        self.cov = m.angular_velocity_covariance[8]

    def on_tf(self, m):
        if self.tf_count_on:
            self.tf_count += sum(1 for t in m.transforms
                                 if t.header.frame_id == self.fp + 'odom' and t.child_frame_id == self.fp + 'base_footprint')

    # --- helpers ---
    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, seconds):
        end = self.sim_now() + seconds
        while rclpy.ok() and self.sim_now() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def drive(self, v, w, seconds):
        end = self.sim_now() + seconds
        while rclpy.ok() and self.sim_now() < end:
            m = TwistStamped()
            m.twist.linear.x, m.twist.angular.z = v, w
            self.cmd.publish(m)
            self.wait(0.05)
        for _ in range(20):                       # stop and settle (about 3 s)
            self.cmd.publish(TwistStamped())
            self.wait(0.15)

    def snap(self):
        return {'truth': self.truth, 'raw': self.raw, 'filt': self.filt}

    @staticmethod
    def delta(a, b):
        """Motion from pose a to pose b, in a's frame: (forward, left, yaw)."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        c, s = math.cos(a[2]), math.sin(a[2])
        return (c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2]))

    def report(self, label, s0, s1):
        t = self.delta(s0['truth'], s1['truth'])
        print(f'\n[{label}] truth: forward {t[0]:+.3f} m, left {t[1]:+.3f} m, yaw {math.degrees(t[2]):+.2f} deg')
        for name in ('raw', 'filt'):
            if s0[name] is None or s1[name] is None:
                print(f'   {name:4}: NO DATA')
                continue
            d = self.delta(s0[name], s1[name])
            err = math.hypot(d[0] - t[0], d[1] - t[1])
            yerr = math.degrees(wrap(d[2] - t[2]))
            print(f'   {name:4}: forward {d[0]:+.3f} m, left {d[1]:+.3f} m, yaw {math.degrees(d[2]):+.2f} deg'
                  f'   error: position {err * 1000:.1f} mm, yaw {yerr:+.2f} deg')

    # --- tests ---
    def t_stationary(self):
        print('\n== Stationary, 30 s simulation time ==')
        self.gyro.clear()
        self.tf_count, self.tf_count_on = 0, True
        s0, t0 = self.snap(), self.sim_now()
        self.wait(30.0)
        s1, dt = self.snap(), self.sim_now() - t0
        self.tf_count_on = False
        self.report('stationary drift', s0, s1)
        if self.gyro:
            print(f'   IMU gyro z: mean {statistics.fmean(self.gyro):+.5f} rad/s, '
                  f'stddev {statistics.pstdev(self.gyro):.5f}, samples {len(self.gyro)}, '
                  f'covariance on /imu/data_cov {self.cov}')
        else:
            print('   IMU: NO DATA on /imu/data_cov (is the relay running and sensors:=light or full?)')
        rate = self.tf_count / dt
        pubs = sorted({i.node_name for i in self.get_publishers_info_by_topic(f'{self.ns}/tf')})
        verdict = 'one publisher' if 0.8 * EKF_HZ <= rate <= 1.2 * EKF_HZ else 'CHECK: not the configured rate'
        print(f'   TF odom->base_footprint: {rate:.1f} messages/s (EKF {EKF_HZ:.0f} Hz) -> {verdict}')
        print(f'   Publishers of /tf: {", ".join(pubs)}')

    def t_straight(self):
        print('\n== Straight line: 0.2 m/s for 10 s, then reverse ==')
        for label, v in (('forward', 0.2), ('reverse', -0.2)):
            s0 = self.snap()
            self.drive(v, 0.0, 10.0)
            self.report(label, s0, self.snap())

    def t_arc(self):
        print('\n== Arcs at 0.2 m/s: left (+0.2 rad/s) then right (-0.2 rad/s), 10 s each ==')
        for label, w in (('left arc', 0.2), ('right arc', -0.2)):
            s0 = self.snap()
            self.drive(0.2, w, 10.0)
            self.report(label, s0, self.snap())

    def t_pivot(self):
        print('\n== Pivot in place (wheel at 90 deg): +0.2 rad/s for 8 s, then -0.2 rad/s. OPTIONAL ==')
        for label, w in (('pivot left', 0.2), ('pivot right', -0.2)):
            s0 = self.snap()
            self.drive(0.0, w, 8.0)
            self.report(label, s0, self.snap())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('world')
    ap.add_argument('--robot-id', default='')
    ap.add_argument('--cmd-topic', default=None, help='default /<id>/tricycle_controller/cmd_vel')
    ap.add_argument('--tests', default='stationary,straight,arc')
    a = ap.parse_args()
    rclpy.init()
    rid = a.robot_id.strip('/')
    node = Check(a.world, a.cmd_topic or (f'/{rid}' if rid else '') + '/tricycle_controller/cmd_vel', rid)
    try:
        print('Waiting for truth, raw odometry and filtered odometry ...')
        while rclpy.ok() and node.sim_now() <= 0.0:       # the deadline needs a real clock first
            rclpy.spin_once(node, timeout_sec=0.05)
        end = node.sim_now() + 30.0
        while rclpy.ok() and (None in (node.truth, node.raw, node.filt)) and node.sim_now() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        missing = [n for n, v in (('Gazebo truth', node.truth), ('/tricycle_controller/odom', node.raw),
                                  ('/odom (EKF)', node.filt)) if v is None]
        if missing:
            print('MISSING:', ', '.join(missing), '. Start robot_sim.launch.py ekf:=true first.')
            return 1
        for name in a.tests.split(','):
            getattr(node, f't_{name.strip()}')()
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd.publish(TwistStamped())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
