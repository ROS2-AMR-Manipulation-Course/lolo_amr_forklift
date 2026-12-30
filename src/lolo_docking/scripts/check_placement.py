#!/usr/bin/env python3
"""Placement check: where is the pallet that was just put down? (stage D6)

Run from the exit position, about 1.4 to 1.6 m in front of the dropped pallet, with the fork camera
looking at it. Reads the pallet's markers (all of them, 10 frames), turns the pallet pose into the map
frame with the localisation (TF map to base_footprint) and compares it with the slot.

    ros2 run lolo_docking check_placement.py --marker 8 --slot 19.75 5.75 0.0 --ros-args -p use_sim_time:=true

Exit 0 the pallet is there and inside the tolerance / 1 not seen or outside / 2 interrupted.
The pallet pose is the camera reading (millimetres) combined with the robot pose in the map, so its
accuracy in the map is that of the localisation. It shows that a pallet stands at the slot, not
more. slot = x y yaw of the pallet CENTRE in the map; yaw is the direction from the robot into the pallet.
Not a safety function.
"""
import argparse
import math
import signal
import statistics
import sys
import time

import rclpy
from dock_verified import FRAMES, MARKERS_REQUIRED, ROTATION_PITCH, SLOT_STEP, quat_multiply, rotate
from geometry_msgs.msg import PoseStamped
from lolo_interfaces.msg import ArucoMarkers
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformException, TransformListener

HALF_PALLET = 0.6       # m, marker face to pallet centre (1.2 m long pallets)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def pallet_in_base(cam_translation, cam_rotation, marker_position, marker_orientation):
    """(centre x, centre y, axis yaw) of the pallet in base_footprint. The axis points from the marker face into the pallet."""
    p = rotate(cam_rotation, marker_position)
    px, py = cam_translation[0] + p[0], cam_translation[1] + p[1]
    extra = (0.0, math.sin(ROTATION_PITCH / 2), 0.0, math.cos(ROTATION_PITCH / 2))
    axis = yaw_of(quat_multiply(quat_multiply(cam_rotation, marker_orientation), extra))
    return px + HALF_PALLET * math.cos(axis), py + HALF_PALLET * math.sin(axis), axis


def to_map(base_in_map, centre_x, centre_y, axis):
    """Pallet centre and axis in the map from the robot pose (x, y, yaw) in the map."""
    bx, by, bt = base_in_map
    c, s = math.cos(bt), math.sin(bt)
    return bx + c * centre_x - s * centre_y, by + s * centre_x + c * centre_y, wrap(bt + axis)


def placement_error(pallet, slot):
    """(dx m, dy m, dyaw deg) of the pallet against the slot, both (x, y, yaw) in the map."""
    return pallet[0] - slot[0], pallet[1] - slot[1], math.degrees(wrap(pallet[2] - slot[2]))


def outside(error, tol_xy, tol_yaw_deg):
    dx, dy, dyaw = error
    if max(abs(dx), abs(dy)) > tol_xy:
        return f'position error {dx * 1000:+.0f} mm, {dy * 1000:+.0f} mm is outside {tol_xy * 1000:.0f} mm'
    if abs(dyaw) > tol_yaw_deg:
        return f'angle error {dyaw:+.2f} deg is outside {tol_yaw_deg:.1f} deg'
    return None


class Check(Node):
    def __init__(self, marker, slot, name='check_placement'):
        super().__init__(name)
        self.marker, self.slot = marker, slot
        self.tol_xy = self.declare_parameter('tolerance_xy', 0.15).value        # m, from the user
        self.tol_yaw = self.declare_parameter('tolerance_yaw_deg', 2.0).value   # deg, from the user
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.count = 0
        self.poses = []
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(PoseStamped, 'aruco_dock_pose', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(ArucoMarkers, 'aruco/markers', self.on_markers, qos_profile_sensor_data)

    def on_markers(self, msg):
        self.count = sum(i % SLOT_STEP == self.marker for i in msg.marker_ids)

    def on_pose(self, msg):
        if self.count >= MARKERS_REQUIRED:
            self.poses.append(msg)

    def read_pallet(self):
        """(pallet centre x, y, axis in base_footprint), (robot x, y, yaw in the map), or None with the error logged."""
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.poses.clear()
        end = time.monotonic() + 10.0
        while len(self.poses) < FRAMES and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if len(self.poses) < FRAMES:
            self.get_logger().error(f'NO PALLET SEEN: only {len(self.poses)} frames with {MARKERS_REQUIRED} markers '
                                    f'of pallet {self.marker}')
            return None
        found = []
        try:
            robot = self.robot_in_map()
            for msg in self.poses[:FRAMES]:
                cam = self.buffer.lookup_transform(self.base_frame, msg.header.frame_id, rclpy.time.Time()).transform
                t, r, p, o = cam.translation, cam.rotation, msg.pose.position, msg.pose.orientation
                found.append(pallet_in_base((t.x, t.y, t.z), (r.x, r.y, r.z, r.w), (p.x, p.y, p.z), (o.x, o.y, o.z, o.w)))
        except TransformException as error:
            self.get_logger().error(f'CHECK FAILED: no transform: {error}')
            return None
        # the axis is near +/-pi when aligned: take the median of the differences to the first reading
        axis = found[0][2] + statistics.median(wrap(f[2] - found[0][2]) for f in found)
        return (statistics.median(f[0] for f in found), statistics.median(f[1] for f in found), wrap(axis)), robot

    def robot_in_map(self):
        base = self.buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time()).transform
        return (base.translation.x, base.translation.y,
                yaw_of((base.rotation.x, base.rotation.y, base.rotation.z, base.rotation.w)))

    def run(self):
        reading = self.read_pallet()
        if reading is None:
            return False
        centre, robot = reading
        pallet = to_map(robot, *centre)
        error = placement_error(pallet, self.slot)
        text = (f'pallet at map x {pallet[0]:.3f} y {pallet[1]:.3f} yaw {math.degrees(pallet[2]):.2f} deg; '
                f'against the slot: {error[0] * 1000:+.0f} mm, {error[1] * 1000:+.0f} mm, {error[2]:+.2f} deg')
        problem = outside(error, self.tol_xy, self.tol_yaw)
        if problem:
            self.get_logger().error(f'PLACED OUTSIDE THE TOLERANCE: {problem} ({text})')
            return False
        self.get_logger().info(f'PLACED: {text}')
        return True


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--marker', type=int, required=True, help='pallet marker id')
    parser.add_argument('--slot', type=float, nargs=3, required=True, metavar=('X', 'Y', 'YAW'),
                        help='pallet centre in the map [m, m, rad]')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = Check(args.marker, tuple(args.slot))
    try:
        code = 0 if node.run() else 1
    except KeyboardInterrupt:
        code = 2
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
