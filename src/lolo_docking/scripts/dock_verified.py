#!/usr/bin/env python3
"""Dock, check the result with the fork camera, and retry if it is not aligned (stage D2b, simulation).

    dock -> read the markers -> forks would go in: success (exit 0)
                             -> outside: pull forward to the start point and dock again
After the last attempt it reports failure (exit 1) and the robot stays where it stopped. Do NOT
insert the forks unless the exit code is 0. A docking or undocking action that fails, or no valid
marker reading, ends the run at once: only an alignment miss is retried. Ctrl+C cancels (exit 2).

The robot MOVES. Pulling forward drives about staging_x_offset (1.25 m) ahead with NO obstacle
check: this path bypasses the collision monitor, and docking_server's own check is off. Nothing
here is a safety function.

Needs the running docking_server (drive:=true), teleop_mux and lolo_perception for the same pallet.

    ros2 run lolo_docking dock_verified.py --dock pallet_8 --marker 8 --ros-args -p use_sim_time:=true
"""
import argparse
import math
import signal
import statistics
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lolo_interfaces.msg import ArucoMarkers
from nav2_msgs.action import DockRobot, UndockRobot
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformException, TransformListener

# external_detection_rotation_pitch in config/docking_server.yaml (a test keeps them equal)
ROTATION_PITCH = 1.5708
# The test is the predicted side offset of the tines along a straight insertion (stage D3b).
# Valid for the 0.88 m marker pallets: 55 mm clearance (D3a: contact between 52 and 60 mm), camera
# prediction error at most 4.5 mm. Another pallet or fork spacing needs a new limit.
MAX_OFFSET_M = 0.045
MAX_ANGLE_DEG = 2.0         # guard only: camera accuracy was measured up to 1.8 deg
DOCK_DISTANCE = 1.46        # base_footprint to pallet face, = -external_detection_translation_x
BLOCK_DEPTHS = (0.0, 0.6725)  # face and far side of the second block row; the offset is linear between
FRAMES = 10
MARKERS_REQUIRED = 3
SLOT_STEP = 30      # marker ids of one pallet: id, id + 30, id + 60 (= ID_STEP of lolo_perception)


def quat_multiply(a, b):
    """Quaternions as (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def rotate(q, v):
    x, y, z, w = q
    return quat_multiply(quat_multiply(q, (v[0], v[1], v[2], 0.0)), (-x, -y, -z, w))[:3]


def alignment(cam_translation, cam_rotation, marker_position, marker_orientation):
    """(angle_rad, side_m) of the robot against the pallet, from one marker pose in the camera frame.

    Both are 0 when the robot's rear axis is on the pallet's centre line. Positive angle means the
    robot is turned counter-clockwise from aligned; side is the offset of base_footprint.
    """
    px, py = (t + r for t, r in zip(cam_translation[:2], rotate(cam_rotation, marker_position)[:2]))
    extra = (0.0, math.sin(ROTATION_PITCH / 2), 0.0, math.cos(ROTATION_PITCH / 2))
    x, y, z, w = quat_multiply(quat_multiply(cam_rotation, marker_orientation), extra)
    dock_yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))  # points into the pallet
    error = dock_yaw - math.pi                                          # aligned: straight back
    angle = -math.atan2(math.sin(error), math.cos(error))
    side = math.sin(dock_yaw) * px - math.cos(dock_yaw) * py
    return angle, side


def predicted_offset(angle, side, distance=DOCK_DISTANCE):
    """Largest signed side offset [m] of the tines inside the pallet if the robot reverses straight."""
    return max((side + (distance + z) * math.sin(angle) for z in BLOCK_DEPTHS), key=abs)


def judge(readings, max_offset_m=MAX_OFFSET_M, max_angle_deg=MAX_ANGLE_DEG):
    """(accepted, angle_deg, side_m, offset_m) from the medians of several (angle_rad, side_m) readings.

    The offset is calculated for each reading first: the camera's angle and side errors cancel in it.
    """
    angle = math.degrees(statistics.median(r[0] for r in readings))
    side = statistics.median(r[1] for r in readings)
    offset = statistics.median(predicted_offset(*r) for r in readings)
    return abs(offset) <= max_offset_m and abs(angle) <= max_angle_deg, angle, side, offset


class DockVerified(Node):

    def __init__(self, marker):
        super().__init__('dock_verified')
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.marker = marker
        self.poses = []
        self.marker_count = 0
        self.pending = None     # future of a goal sent but not yet answered
        self.goal = None        # accepted goal that is still running
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(PoseStamped, 'aruco_dock_pose', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(ArucoMarkers, 'aruco/markers', self.on_markers, qos_profile_sensor_data)
        self.dock_client = ActionClient(self, DockRobot, 'dock_robot')
        self.undock_client = ActionClient(self, UndockRobot, 'undock_robot')

    def on_markers(self, msg):
        self.marker_count = sum(i % SLOT_STEP == self.marker for i in msg.marker_ids)

    def on_pose(self, msg):
        if self.marker_count >= MARKERS_REQUIRED:
            self.poses.append(msg)

    def spin_until(self, done, timeout):
        end = time.monotonic() + timeout
        while not done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return done()

    def run_action(self, client, goal, timeout):
        """True only if the goal was accepted and succeeded within the timeout."""
        if not client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('docking_server action not available')
            return False
        self.pending = client.send_goal_async(goal)
        if not self.spin_until(self.pending.done, 10.0):
            self.get_logger().error('no answer to the goal')
            self.cancel()
            return False
        handle, self.pending = self.pending.result(), None
        if not handle.accepted:
            self.get_logger().error('goal rejected')
            return False
        self.goal = handle
        result = handle.get_result_async()
        if not self.spin_until(result.done, timeout):
            self.get_logger().error(f'no result after {timeout:.0f} s, cancelling')
            self.cancel()
            return False
        self.goal = None
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.success:
            self.get_logger().error(f'action failed, error code {response.result.error_code}')
            return False
        return True

    def cancel(self):
        if self.pending is not None:
            if self.spin_until(self.pending.done, 3.0) and self.pending.result().accepted:
                self.goal = self.pending.result()
            self.pending = None
        if self.goal is not None:
            self.spin_until(self.goal.cancel_goal_async().done, 3.0)
            self.goal = None

    def read_alignment(self):
        """Readings taken after the robot has stopped, or None."""
        self.spin_until(lambda: False, 1.5)
        self.poses.clear()
        if not self.spin_until(lambda: len(self.poses) >= FRAMES, 10.0):
            self.get_logger().error(f'only {len(self.poses)} frames with {MARKERS_REQUIRED} markers of '
                                    f'pallet {self.marker}')
            return None
        readings = []
        for msg in self.poses[:FRAMES]:
            try:
                camera = self.buffer.lookup_transform(self.base_frame, msg.header.frame_id,
                                                      rclpy.time.Time()).transform
            except TransformException as error:
                self.get_logger().error(f'no transform to the camera: {error}')
                return None
            t, r = camera.translation, camera.rotation
            p, o = msg.pose.position, msg.pose.orientation
            readings.append(alignment((t.x, t.y, t.z), (r.x, r.y, r.z, r.w),
                                      (p.x, p.y, p.z), (o.x, o.y, o.z, o.w)))
        return readings

    def run(self, dock_id, dock_type, attempts):
        for attempt in range(1, attempts + 1):
            goal = DockRobot.Goal(use_dock_id=True, dock_id=dock_id, navigate_to_staging_pose=False)
            if not self.run_action(self.dock_client, goal, 60.0):
                break
            readings = self.read_alignment()
            if readings is None:
                break
            accepted, angle, side, offset = judge(readings)
            self.get_logger().info(
                f'attempt {attempt}/{attempts}: angle {angle:+.2f} deg, side {side * 1000:+.1f} mm, offset in '
                f'pallet {offset * 1000:+.1f} mm (limit {MAX_OFFSET_M * 1000:.0f}): {"OK" if accepted else "MISS"}')
            if accepted:
                self.get_logger().info(f'DOCKED AND VERIFIED after {attempt} attempt(s)')
                return True
            if attempt == attempts:
                break
            self.get_logger().info('pulling forward to try again')
            undock = UndockRobot.Goal(dock_type=dock_type, max_undocking_time=30.0)
            # wall time: must exceed max_undocking_time (30 s of sim time) also when the sim is slow
            if not self.run_action(self.undock_client, undock, 150.0):
                break
        self.get_logger().error('DOCKING NOT VERIFIED: do not insert the forks')
        return False


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--dock', default='pallet_8', help='dock id in the dock database')
    parser.add_argument('--marker', type=int, default=8, help='pallet marker id (as target_marker_id)')
    parser.add_argument('--dock-type', default='pallet_dock')
    parser.add_argument('--attempts', type=int, default=3)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    # keep the context alive on Ctrl+C so that the running goal can still be cancelled
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = DockVerified(args.marker)
    try:
        code = 0 if node.run(args.dock, args.dock_type, args.attempts) else 1
    except KeyboardInterrupt:
        node.get_logger().warn('interrupted, cancelling')
        node.cancel()
        code = 2
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
