#!/usr/bin/env python3
"""Insert the forks straight into a pallet after a verified docking, or pull straight out (stage D3c, simulation).

    ros2 run lolo_docking insert_forks.py --marker 8 --ros-args -p use_sim_time:=true          # insert
    ros2 run lolo_docking insert_forks.py --retract 1.15 --ros-args -p use_sim_time:=true      # pull out
    ros2 run lolo_docking insert_forks.py --marker 11 --fork-height 1.465 ...    # pallet on a rack beam
    ros2 run lolo_docking insert_forks.py --marker 8 --speed 0.08 ...            # faster (default 0.05, at most 0.15)

Insert: checks its OWN camera reading first (3 markers, predicted offset and distance in range, forks
at the expected height (down by default), robot stopped), then reverses straight until base_footprint is 0.31 m from the pallet face. It
never steers. It stops on: heading change, no progress, stale odometry, markers disagreeing with the
starting line or lost while they should be visible, timeout, or Ctrl+C. After a stop it does nothing
else; it prints the retract command and a person decides.

Retract: drives straight FORWARD by the given distance, with the heading, progress, odometry and time
checks only. It does not look for obstacles.

Exit code 0 = finished, 1 = refused or stopped, 2 = interrupted.

The robot MOVES. No contact, fork-tip, pallet-presence or obstacle sensing: this is NOT a safety
function. Commands go to lolo_teleop/nav/cmd_vel, so manual takeover and the motion gate still apply.
Do not run it while a navigation or docking goal is active.
"""
import argparse
import math
import signal
import statistics
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from lolo_interfaces.msg import ArucoMarkers
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

from dock_verified import (FRAMES, MARKERS_REQUIRED, SLOT_STEP, alignment, judge, predicted_offset,
                           rotate)

STOP_DISTANCE = 0.31            # base_footprint to face; the carriage bracket touches at about 0.284
START_DISTANCE = (1.40, 1.55)   # where a docking ends
SPEED = 0.05                    # m/s, the tested speed: default cruise speed and the speed of the last SLOW_DISTANCE
SPEED_MAX = 0.15                # m/s, --speed above this is refused
SLOW_DISTANCE = 0.15            # m before the stop point: an insertion ramps down to SPEED over this distance


def speed_profile(cruise, remaining, slow_end):
    """Speed [m/s, positive] for the distance still to drive. Ramps linearly from cruise (SLOW_DISTANCE or more to
    go) down to SPEED at the stop point when slow_end is set and cruise is above SPEED; else cruise."""
    if not slow_end or cruise <= SPEED:
        return cruise
    return SPEED + (cruise - SPEED) * max(0.0, min(1.0, remaining / SLOW_DISTANCE))
MAX_RETRACT = 1.30              # m
MAX_HEADING_DEG = 0.3
STALL_TIME, STALL_DISTANCE = 3.0, 0.02     # s (ROS time), m
ODOM_TIMEOUT = 0.5              # s (wall time)
MARKERS_VISIBLE_UNTIL = 0.90    # m to the face; they leave the view at about 0.74
MARKER_LOSS_TIME = 1.0          # s (ROS time)
MAX_LINE_ERROR = 0.015          # m, camera offset now against the offset at the start
BAD_FRAMES = 5
LIFT_JOINTS = ('mast_lift_joint', 'fork_carriage_joint')
LIFT_DOWN = 0.01                # m per stage: allowed error of the fork height
FORK_OFFSET = 0.045             # tine top above the floor with both stages at 0 (PROVISIONAL, as lift_supervisor.py)
STAGES = 2


def stage_position(fork_height):
    """Position of EACH lift stage [m] for a tine top height [m]; both stages move equally (lift_supervisor.py)."""
    return max(fork_height - FORK_OFFSET, 0.0) / STAGES


def marker_in_base(cam_translation, cam_rotation, marker_position):
    return tuple(t + r for t, r in zip(cam_translation[:2], rotate(cam_rotation, marker_position)[:2]))


def face_distance(angle, px, py):
    """Distance from base_footprint to the pallet face, along the pallet axis."""
    return -math.cos(angle) * px + math.sin(angle) * py


def start_problem(readings, lift_positions, speed, expected=0.0):
    """Reason not to start, or None. readings: list of (angle_rad, side_m, distance_m)."""
    if any(p is None for p in lift_positions):
        return 'lift joint state unknown'
    if any(abs(p - expected) > LIFT_DOWN for p in lift_positions):
        where = 'down' if expected == 0.0 else f'at {expected:.3f} m per stage'
        return f'forks not {where} ({", ".join(f"{p:.3f}" for p in lift_positions)} m)'
    if abs(speed) > 0.01:
        return f'robot is moving ({speed:.3f} m/s)'
    distance = statistics.median(r[2] for r in readings)
    if not START_DISTANCE[0] <= distance <= START_DISTANCE[1]:
        return f'distance to the face {distance:.2f} m, need {START_DISTANCE[0]} to {START_DISTANCE[1]} m: dock first'
    accepted, angle, side, offset = judge([r[:2] for r in readings])
    if not accepted:
        return (f'not aligned: angle {angle:+.2f} deg, side {side * 1000:+.1f} mm, offset in pallet '
                f'{offset * 1000:+.1f} mm: dock first')
    return None


class InsertForks(Node):

    def __init__(self, marker, fork_height=FORK_OFFSET, speed=SPEED):
        super().__init__('insert_forks')
        self.speed = speed
        self.expected_stage = stage_position(fork_height)
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.max_time = self.declare_parameter('max_time', 90.0).value     # s, ROS time
        # s, wall time without odometry before the robot is stopped. A slow simulation pauses: see docking.launch.py
        self.odom_timeout = self.declare_parameter('odom_timeout', ODOM_TIMEOUT).value
        self.marker = marker
        self.marker_count = 0
        self.poses = []
        self.odom = None
        self.odom_wall = 0.0
        self.lift = dict.fromkeys(LIFT_JOINTS)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(PoseStamped, 'aruco_dock_pose', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(ArucoMarkers, 'aruco/markers', self.on_markers, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.command = self.create_publisher(TwistStamped, 'lolo_teleop/nav/cmd_vel', 10)

    def on_markers(self, msg):
        self.marker_count = sum(i % SLOT_STEP == self.marker for i in msg.marker_ids)

    def on_pose(self, msg):
        if self.marker_count >= MARKERS_REQUIRED:
            self.poses.append(msg)

    def on_odom(self, msg):
        self.odom = msg
        self.odom_wall = time.monotonic()

    def on_joints(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in self.lift:
                self.lift[name] = position

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def heading(self):
        q = self.odom.pose.pose.orientation
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def send(self, speed):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x = speed
        self.command.publish(msg)

    def stop(self):
        for _ in range(10):
            self.send(0.0)
            self.spin_for(0.05)

    def reading(self, msg):
        """(angle_rad, side_m, distance_m) from one marker pose, or None without the camera transform."""
        try:
            camera = self.buffer.lookup_transform(self.base_frame, msg.header.frame_id,
                                                  rclpy.time.Time()).transform
        except TransformException:
            return None
        t, r, p, o = camera.translation, camera.rotation, msg.pose.position, msg.pose.orientation
        translation, rotation, position = (t.x, t.y, t.z), (r.x, r.y, r.z, r.w), (p.x, p.y, p.z)
        angle, side = alignment(translation, rotation, position, (o.x, o.y, o.z, o.w))
        return angle, side, face_distance(angle, *marker_in_base(translation, rotation, position))

    def drive(self, speed, distance, check_markers=None, slow_end=False):
        """Drive straight; speed is signed. slow_end: ramp down to SPEED over the last SLOW_DISTANCE.
        Returns (reason or None, distance travelled)."""
        x0, y0, yaw0 = self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.heading()
        start = self.now()
        wall_limit = time.monotonic() + 5 * self.max_time    # backstop if the ROS clock stops
        mark_time, mark_distance = start, 0.0
        travelled, bad, seen = 0.0, 0, start
        self.poses.clear()
        reason = None
        while travelled < distance:
            self.send(math.copysign(speed_profile(abs(speed), distance - travelled, slow_end), speed))
            self.spin_for(0.05)
            now = self.now()
            position = self.odom.pose.pose.position
            travelled = math.hypot(position.x - x0, position.y - y0)
            turned = math.degrees(math.atan2(math.sin(self.heading() - yaw0), math.cos(self.heading() - yaw0)))
            if time.monotonic() - self.odom_wall > self.odom_timeout:
                reason = 'no odometry'
            elif abs(turned) > MAX_HEADING_DEG:
                reason = f'heading changed {turned:+.2f} deg'
            elif now - start > self.max_time or time.monotonic() > wall_limit:
                reason = 'timeout'
            elif now - mark_time > STALL_TIME:
                if travelled - mark_distance < STALL_DISTANCE:
                    reason = 'no progress (blocked, motion gate, or manual control)'
                mark_time, mark_distance = now, travelled
            if reason is None and check_markers is not None:
                start_distance, start_offset = check_markers
                visible = start_distance - travelled > MARKERS_VISIBLE_UNTIL
                for msg in self.poses:
                    seen = now
                    r = self.reading(msg)
                    if r is None or r[2] <= MARKERS_VISIBLE_UNTIL:
                        continue
                    error = predicted_offset(r[0], r[1], r[2]) - start_offset
                    bad = bad + 1 if abs(error) > MAX_LINE_ERROR else 0
                    if bad >= BAD_FRAMES:
                        reason = f'markers disagree with the starting line by {error * 1000:+.0f} mm'
                        break
                self.poses.clear()
                if reason is None and visible and now - seen > MARKER_LOSS_TIME:
                    reason = 'markers lost'
            if reason:
                break
        self.stop()
        self.spin_for(1.0)
        position = self.odom.pose.pose.position
        return reason, math.hypot(position.x - x0, position.y - y0)

    def ready(self):
        self.spin_for(1.5)
        if self.odom is None or time.monotonic() - self.odom_wall > self.odom_timeout:
            self.get_logger().error('REFUSED: no odometry')
            return False
        return True

    def insert(self):
        if not self.ready():
            return False
        self.poses.clear()
        end = time.monotonic() + 10.0
        while len(self.poses) < FRAMES and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        readings = [r for r in map(self.reading, self.poses[:FRAMES]) if r is not None]
        if len(readings) < FRAMES:
            self.get_logger().error(f'REFUSED: only {len(readings)} readings with {MARKERS_REQUIRED} markers '
                                    f'of pallet {self.marker}')
            return False
        problem = start_problem(readings, [self.lift[j] for j in LIFT_JOINTS], self.odom.twist.twist.linear.x,
                               self.expected_stage)
        if problem:
            self.get_logger().error(f'REFUSED: {problem}')
            return False
        distance = statistics.median(r[2] for r in readings)
        offset = statistics.median(predicted_offset(*r) for r in readings)
        goal = distance - STOP_DISTANCE
        self.get_logger().info(f'inserting {goal:.3f} m, predicted offset {offset * 1000:+.1f} mm')
        reason, travelled = self.drive(-self.speed, goal, check_markers=(distance, offset), slow_end=True)
        retract = f'to pull out: ros2 run lolo_docking insert_forks.py --retract {travelled:.3f}'
        if reason:
            self.get_logger().error(f'STOPPED after {travelled:.3f} m: {reason}. {retract}')
            return False
        self.get_logger().info(f'INSERTED {travelled:.3f} m. {retract}')
        return True

    def retract(self, distance):
        if not self.ready():
            return False
        self.get_logger().info(f'pulling out {distance:.3f} m')
        reason, travelled = self.drive(self.speed, distance)
        if reason:
            self.get_logger().error(f'STOPPED after {travelled:.3f} m of {distance:.3f}: {reason}')
            return False
        self.get_logger().info(f'RETRACTED {travelled:.3f} m')
        return True


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--marker', type=int, default=8, help='pallet marker id')
    parser.add_argument('--fork-height', type=float, default=FORK_OFFSET, metavar='METRES',
                        help=f'tine top above the floor the forks must be at to insert (default {FORK_OFFSET}: down)')
    parser.add_argument('--speed', type=float, default=SPEED, metavar='M_PER_S',
                        help=f'cruise speed (default {SPEED}, tested; at most {SPEED_MAX}). An insertion slows to {SPEED} '
                             f'over the last {SLOW_DISTANCE} m; a pull-out keeps the speed')
    parser.add_argument('--retract', type=float, metavar='METRES', help='pull straight out instead of inserting')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not FORK_OFFSET <= args.fork_height <= FORK_OFFSET + STAGES * 1.0:
        parser.error(f'--fork-height must be {FORK_OFFSET} to {FORK_OFFSET + STAGES * 1.0} m')
    if not 0.0 < args.speed <= SPEED_MAX:
        parser.error(f'--speed must be above 0 and at most {SPEED_MAX}')
    if args.retract is not None and not 0.0 < args.retract <= MAX_RETRACT:
        parser.error(f'--retract must be above 0 and at most {MAX_RETRACT}')

    # keep the context alive on Ctrl+C so that a stop command can still be sent
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = InsertForks(args.marker, args.fork_height, args.speed)
    try:
        ok = node.insert() if args.retract is None else node.retract(args.retract)
        code = 0 if ok else 1
    except KeyboardInterrupt:
        node.stop()
        node.get_logger().warn('interrupted, stopped. Check where the forks are before moving')
        code = 2
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
