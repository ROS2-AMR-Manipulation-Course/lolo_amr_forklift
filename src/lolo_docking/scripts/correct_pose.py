#!/usr/bin/env python3
"""Correct the localisation from a marked pallet whose position is surveyed (stage D6).

Run standing still in front of the pallet (after docking to it). The camera gives the pallet in the robot
frame to millimetres; with the pallet's known map pose this gives the robot's map pose, which is sent to AMCL
on /initialpose.

    ros2 run lolo_docking correct_pose.py --marker 8 --reference 19.75 5.75 0.0 --ros-args -p use_sim_time:=true

reference = x y yaw of the pallet CENTRE in the map; yaw is the direction from the robot into the pallet.
ASSUMPTION: the pallet really stands there. A pallet that was put down 5 cm off makes the localisation 5 cm
wrong. Use it only for a fixed or surveyed object. A shift larger than the limits is not applied.
Exit 0 corrected / 1 not applied / 2 interrupted. Does not move the robot. Not a safety function.
"""
import argparse
import math
import signal
import sys
import time

import rclpy
from check_placement import Check, interrupt, wrap
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from tf2_ros import TransformException

STD_XY = 0.02           # m, covariance given to AMCL, ESTIMATE
STD_YAW_DEG = 1.0       # deg, ESTIMATE
APPLIED_XY = 0.03       # m, TF must come this close to the sent pose
APPLIED_YAW_DEG = 1.0


def robot_from_reference(reference, centre_x, centre_y, axis):
    """Robot (x, y, yaw) in the map from the pallet's map pose and the pallet pose in base_footprint."""
    x, y, yaw = reference
    bt = wrap(yaw - axis)
    c, s = math.cos(bt), math.sin(bt)
    return x - (c * centre_x - s * centre_y), y - (s * centre_x + c * centre_y), bt


def shift(old, new):
    """(distance m, turn deg) between two (x, y, yaw) poses."""
    return math.hypot(new[0] - old[0], new[1] - old[1]), math.degrees(abs(wrap(new[2] - old[2])))


def shift_problem(distance, turn_deg, max_distance, max_turn_deg):
    if distance > max_distance:
        return f'shift {distance * 1000:.0f} mm is above the limit {max_distance * 1000:.0f} mm'
    if turn_deg > max_turn_deg:
        return f'turn {turn_deg:.1f} deg is above the limit {max_turn_deg:.1f} deg'
    return None


class Correct(Check):
    def __init__(self, marker, reference):
        super().__init__(marker, reference, 'correct_pose')
        self.max_shift = self.declare_parameter('max_shift', 0.40).value           # m, ESTIMATE
        self.max_turn = self.declare_parameter('max_turn_deg', 10.0).value         # deg, ESTIMATE
        self.publisher = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)

    def send(self, pose):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = STD_XY ** 2
        msg.pose.covariance[35] = math.radians(STD_YAW_DEG) ** 2
        self.publisher.publish(msg)

    def run(self):
        reading = self.read_pallet()
        if reading is None:
            return False
        centre, old = reading
        new = robot_from_reference(self.slot, *centre)
        distance, turn = shift(old, new)
        problem = shift_problem(distance, turn, self.max_shift, self.max_turn)
        if problem:
            self.get_logger().error(f'NOT CORRECTED: {problem}: is the pallet where the database says?')
            return False
        if self.publisher.get_subscription_count() == 0:
            self.get_logger().error('NOT CORRECTED: nobody listens to initialpose')
            return False
        self.send(new)
        end = time.monotonic() + 8.0
        left = None
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                left = shift(self.robot_in_map(), new)
            except TransformException:
                continue
            if left[0] <= APPLIED_XY and left[1] <= APPLIED_YAW_DEG:
                self.get_logger().info(f'CORRECTED: localisation moved {distance * 1000:.0f} mm, {turn:.2f} deg')
                return True
        self.get_logger().error(f'NOT CONFIRMED: sent a shift of {distance * 1000:.0f} mm, but the localisation '
                                f'did not follow (left: {left})')
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--marker', type=int, required=True, help='pallet marker id')
    parser.add_argument('--reference', type=float, nargs=3, required=True, metavar=('X', 'Y', 'YAW'),
                        help='pallet centre in the map [m, m, rad]')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = Correct(args.marker, tuple(args.reference))
    try:
        code = 0 if node.run() else 1
    except KeyboardInterrupt:
        code = 2
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
