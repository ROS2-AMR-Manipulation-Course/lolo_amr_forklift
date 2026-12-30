#!/usr/bin/env python3
"""SIMULATED charging signal for the charging station. There is no battery and no electrical contact.

Publishes sensor_msgs/BatteryState on battery_state, which the charging_dock plugin of docking_server reads:
current is positive ("charging") while the fork camera sees the station marker where it is when the robot is
docked, otherwise negative. The test uses TF base_footprint -> aruco_<station> from lolo_perception, so it is
relative to the station and does not depend on the map localisation. percentage is not simulated (NaN).

A second contact exists for the NOSE-FIRST station dock (docking_server_front): charging while the robot is at
FRONT_POSE in the map, within the same tolerances, because there is no front camera to see a marker.

Never use this with hardware: it reports charging from a camera pose.
"""
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from tf2_ros import Buffer, TransformException, TransformListener

CHARGING_CURRENT, IDLE_CURRENT = 1.0, -0.5      # A, arbitrary; the plugin threshold is 0.5
# map pose of base_footprint when docked nose-first: config/dock_database.yaml charging_station_front
FRONT_POSE = (-0.15, 0.0, 3.14159)


def marker_normal(x, y, z, w):
    """(x, y) in the base frame of the marker's Z axis (out of its face), from its quaternion."""
    return 2 * (x * z + w * y), 2 * (y * z - w * x)


def at_contact(marker_x, marker_y, normal_x, normal_y, distance, tol_xy, tol_yaw_deg):
    """True if the marker is `distance` m behind base_footprint, centred, and facing the robot's front."""
    yaw = math.degrees(math.atan2(normal_y, normal_x))
    return abs(marker_x + distance) <= tol_xy and abs(marker_y) <= tol_xy and abs(yaw) <= tol_yaw_deg


def at_pose(x, y, yaw, target, tol_xy, tol_yaw_deg):
    """True if (x, y, yaw) is within the tolerances of target = (x, y, yaw)."""
    err = math.degrees(math.atan2(math.sin(yaw - target[2]), math.cos(yaw - target[2])))
    return math.hypot(x - target[0], y - target[1]) <= tol_xy and abs(err) <= tol_yaw_deg


class SimCharger(Node):

    def __init__(self):
        super().__init__('sim_charger')
        self.base = self.declare_parameter('base_frame', 'base_footprint').value
        self.marker = self.declare_parameter('marker_frame', 'aruco_9').value
        # = -external_detection_translation_x of charging_dock in docking_server.yaml
        self.distance = self.declare_parameter('dock_distance', 1.46).value
        self.tol_xy = self.declare_parameter('tolerance_xy', 0.05).value
        self.tol_yaw = self.declare_parameter('tolerance_yaw_deg', 5.0).value
        self.max_age = self.declare_parameter('max_marker_age', 1.0).value
        self.front = self.declare_parameter('front_enabled', True).value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        # x, y, yaw of each nose-first station, one after another
        flat = self.declare_parameter('front_poses', list(FRONT_POSE)).value
        self.front_poses = [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]
        self.charging = False
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(BatteryState, 'battery_state', 10)
        self.create_timer(0.1, self.tick)

    def front_contact(self):
        """Nose-first contact: the robot is at FRONT_POSE in the map."""
        if not self.front:
            return False
        try:
            tf = self.buffer.lookup_transform(self.map_frame, self.base, Time())
        except TransformException:
            return False
        if self.get_clock().now() - Time.from_msg(tf.header.stamp) > Duration(seconds=self.max_age):
            return False
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return any(at_pose(t.x, t.y, yaw, pose, self.tol_xy, self.tol_yaw) for pose in self.front_poses)

    def contact(self):
        return self.marker_contact() or self.front_contact()

    def marker_contact(self):
        try:
            tf = self.buffer.lookup_transform(self.base, self.marker, Time())
        except TransformException:
            return False
        if self.get_clock().now() - Time.from_msg(tf.header.stamp) > Duration(seconds=self.max_age):
            return False        # marker not seen lately
        t, q = tf.transform.translation, tf.transform.rotation
        return at_contact(t.x, t.y, *marker_normal(q.x, q.y, q.z, q.w), self.distance, self.tol_xy, self.tol_yaw)

    def tick(self):
        charging = self.contact()
        if charging != self.charging:
            self.charging = charging
            self.get_logger().info('SIMULATED charging started' if charging else 'SIMULATED charging stopped')
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.present = True
        msg.percentage = float('nan')
        msg.current = CHARGING_CURRENT if charging else IDLE_CURRENT
        msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
                                   else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = SimCharger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
