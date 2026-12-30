#!/usr/bin/env python3
"""Give the simulated RGB-D point cloud the frame its coordinates are in.

Gazebo (gz-sensors 8.2.2, observed) stores the cloud with X forward, Y left,
Z up (camera_fork_link) but labels it with the optical frame used by the images,
so ROS would show it rotated. Only header.frame_id is changed; points are not
touched and no TF is published. Subscribes only while someone subscribes to the
output, so that the simulated camera is not rendered for nothing.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


class CloudFrameRelay(Node):
    def __init__(self):
        super().__init__('lolo_cloud_frame_relay')
        self.frame = self.declare_parameter('frame_id', 'camera_fork_link').value
        self.pub = self.create_publisher(PointCloud2, 'output', qos_profile_sensor_data)
        self.sub = None
        self.create_timer(0.5, self.follow_demand)

    def follow_demand(self):
        wanted = self.pub.get_subscription_count() > 0
        if wanted and self.sub is None:
            self.sub = self.create_subscription(
                PointCloud2, 'input', self.relay, qos_profile_sensor_data)
        elif not wanted and self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None

    def relay(self, message):
        message.header.frame_id = self.frame
        self.pub.publish(message)


def main():
    rclpy.init()
    try:
        rclpy.spin(CloudFrameRelay())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
