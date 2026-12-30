#!/usr/bin/env python3
"""SIMULATED emergency-stop source for Gazebo tests (Step 07 Phase 4).

THIS IS NOT A REAL SIGNAL. Gazebo has no emergency-stop signal, so this node lets tests
set one: service /lolo_safety/sim_estop/set (std_srvs/SetBool, true = active) and a
heartbeat /lolo_safety/sim_estop (std_msgs/Bool) at 10 Hz. Starts released.
Real hardware has no such command: the stop is a hardware function, read only here.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class SimEstop(Node):
    def __init__(self):
        super().__init__('sim_estop')
        self.active = False
        self.pub = self.create_publisher(Bool, 'lolo_safety/sim_estop', 10)
        self.create_service(SetBool, 'lolo_safety/sim_estop/set', self._set)
        self.create_timer(0.1, lambda: self.pub.publish(Bool(data=self.active)))
        self.get_logger().warn('SIMULATED emergency stop source (test only, not a real signal)')

    def _set(self, req, resp):
        self.active = bool(req.data)
        resp.success, resp.message = True, f'simulated emergency stop {"ACTIVE" if self.active else "released"}'
        self.get_logger().warn(resp.message)
        return resp


def main():
    rclpy.init()
    node = SimEstop()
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
