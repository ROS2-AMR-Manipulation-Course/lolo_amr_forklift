"""ArUco marker detection on the fork camera.

Design follows forklift_aruco/aruco_node.py of ROS2-AMR-Manipulation-Course/autonomous-mini-forklift
(Apache-2.0): marker list, pose array, annotated image and one PoseStamped for a chosen target marker.
Pallets carry three markers per face (see detector.py): aruco_dock_pose and TF aruco_<pallet> use one pose
computed from all of them. aruco/markers and aruco/poses list the single markers.
LOLO difference: poses are published in the camera optical frame of the image, and TF (not a fixed mount
parameter) places them on the robot, because the camera rises with the forks.
All topic names are relative, so a node namespace gives one detector per robot.
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

from lolo_interfaces.msg import ArucoMarkers
from lolo_perception.detector import MarkerDetector


class ArucoNode(Node):

    def __init__(self):
        super().__init__('aruco_node')
        size = self.declare_parameter('marker_size', 0.06).value
        dictionary = self.declare_parameter('aruco_dictionary_id', 'DICT_4X4_100').value
        self.declare_parameter('target_marker_id', -1)   # pallet number (centre marker); -1 = no dock pose
        self.min_dock_markers = self.declare_parameter('min_dock_markers', 2).value
        self.publish_tf = self.declare_parameter('publish_tf', True).value
        self.frame_prefix = self.declare_parameter('tf_frame_prefix', '').value
        self.detector = MarkerDetector(dictionary, size)
        self.bridge = CvBridge()
        self.camera_matrix = None
        self.distortion = None
        self.markers_pub = self.create_publisher(ArucoMarkers, 'aruco/markers', 10)
        self.poses_pub = self.create_publisher(PoseArray, 'aruco/poses', 10)
        self.image_pub = self.create_publisher(Image, 'aruco/image_raw', qos_profile_sensor_data)
        self.dock_pub = self.create_publisher(PoseStamped, 'aruco_dock_pose', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(CameraInfo, 'camera_fork/color/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, 'camera_fork/color/image_raw', self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f'{dictionary}, marker size {size} m')

    def on_info(self, msg):
        if self.camera_matrix is None:
            self.get_logger().info(f'camera info received: {msg.width}x{msg.height}')
        self.camera_matrix = np.array(msg.k).reshape(3, 3)
        self.distortion = np.array(msg.d) if len(msg.d) else np.zeros(5)

    def on_image(self, msg):
        if self.camera_matrix is None:
            self.get_logger().warn('no camera info yet', throttle_duration_sec=5.0)
            return
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        found = self.detector.detect(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY),
                                     self.camera_matrix, self.distortion)
        if found:
            self.publish(msg.header, found)
        if self.image_pub.get_subscription_count():
            if found:
                cv2.aruco.drawDetectedMarkers(image, [f[3] for f in found],
                                              np.array([[f[0]] for f in found]))
                for _, t, _, _ in found:
                    cv2.putText(image, f'{t[2]:.2f} m', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            out = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
            out.header = msg.header
            self.image_pub.publish(out)

    @staticmethod
    def to_pose(t, q):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in t)
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = (float(v) for v in q)
        return pose

    def publish(self, header, found):
        markers = ArucoMarkers(header=header)
        poses = PoseArray(header=header)
        for marker_id, t, q, _ in found:
            pose = self.to_pose(t, q)
            markers.marker_ids.append(marker_id)
            markers.poses.append(pose)
            poses.poses.append(pose)
        self.markers_pub.publish(markers)
        self.poses_pub.publish(poses)

        target = self.get_parameter('target_marker_id').value   # may be changed at run time
        transforms = []
        pallets = self.detector.pallet_poses(found, self.camera_matrix, self.distortion)
        for pallet, (t, q, count) in pallets.items():
            pose = self.to_pose(t, q)
            if pallet == target:
                if count >= self.min_dock_markers:
                    self.dock_pub.publish(PoseStamped(header=header, pose=pose))
                else:
                    self.get_logger().warn(f'pallet {pallet}: only {count} marker visible, no dock pose',
                                           throttle_duration_sec=5.0)
            if self.publish_tf:
                tf = TransformStamped(header=header, child_frame_id=f'{self.frame_prefix}aruco_{pallet}')
                tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = (
                    float(v) for v in t)
                tf.transform.rotation = pose.orientation
                transforms.append(tf)
        if transforms:
            self.tf.sendTransform(transforms)


def main():
    rclpy.init()
    node = ArucoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
