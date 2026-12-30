"""imu_covariance_relay (Step 09). /imu/data -> /imu/data_cov.

Why: the EKF reads covariances from the message. If the bridged IMU message carries a
zero angular-velocity covariance, the filter would trust the gyro without limit. This
node copies the message and fills ONLY an all-zero angular_velocity_covariance with the
variance of the SIMULATION gyro noise (stddev 0.002 rad/s, config/sim_sensors.yaml; a
simulation choice, not a real sensor value). A covariance that is already set is left
alone. Orientation and acceleration covariances are never touched: those channels are
not fused. Not a safety function.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuCovarianceRelay(Node):
    def __init__(self):
        super().__init__('imu_covariance_relay')
        d = self.declare_parameter
        in_topic = d('input_topic', 'imu/data').value
        out_topic = d('output_topic', 'imu/data_cov').value
        sigma = d('gyro_stddev', 0.002).value          # rad/s, SIMULATION value
        if sigma <= 0.0:
            raise ValueError('gyro_stddev must be positive')
        self.var = sigma * sigma
        self.warned = False
        self.pub = self.create_publisher(Imu, out_topic, 20)
        # The Gazebo bridge publishes the IMU best-effort (sensor data). A default (reliable)
        # subscription is incompatible with it and receives NOTHING, so the EKF never got the gyro.
        self.create_subscription(Imu, in_topic, self.on_imu, qos_profile_sensor_data)
        self.get_logger().info(f'{in_topic} -> {out_topic}, gyro variance {self.var:.3g} '
                               f'if the input covariance is all zero')

    def on_imu(self, msg):
        if all(c == 0.0 for c in msg.angular_velocity_covariance):
            cov = list(msg.angular_velocity_covariance)
            cov[0] = cov[4] = cov[8] = self.var
            msg.angular_velocity_covariance = cov
            if not self.warned:
                self.warned = True
                self.get_logger().info('input gyro covariance is all zero: filled with the '
                                       'simulation noise variance')
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImuCovarianceRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
