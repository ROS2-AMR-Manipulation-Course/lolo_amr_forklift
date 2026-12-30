#!/usr/bin/env python3
"""LOLO motion gate (Step 07 Phase 4). NOT a certified safety function.

The drive command path:  your node -> /lolo_safety/cmd_vel_in -> gate -> drive controller.
The gate forwards a command only while motion is allowed, otherwise it sends ZERO.

Motion is NOT allowed when
  - the emergency-stop state has never been received, or is older than
    estop_state_timeout (unknown or stale counts as ACTIVE, fail-safe);
  - the emergency stop is active;
  - a reset is required: after the stop was active or lost, motion stays blocked until
    a deliberate request on /lolo_safety/reset, and that is refused while the stop is
    active or the state is not valid;
  - the input command is older than input_timeout (zero is sent).

The gate only READS the emergency-stop signal. It never writes or clears it. Release is a
hardware function. Sources: 'mock' (gpio safety/estop_active from mock hardware) or 'sim'
(simulated Bool for Gazebo tests, from sim_estop.py). 'hardware' does not exist yet: the
real signal, wiring and reset rules are UNKNOWN.

It does not depend on the web application or any network service.
"""
import time

import rclpy
from control_msgs.msg import DynamicJointState
from geometry_msgs.msg import TwistStamped
from lolo_interfaces.msg import SafetyState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


class MotionGate(Node):
    def __init__(self):
        super().__init__('motion_gate')
        self.source = self.declare_parameter('estop_source', 'mock').value
        if self.source not in ('mock', 'sim'):
            raise SystemExit("estop_source must be 'mock' or 'sim'. 'hardware' is not available: "
                             'the real emergency-stop signal is unknown.')
        self.timeout = self.declare_parameter('estop_state_timeout', 1.0).value
        self.input_timeout = self.declare_parameter('input_timeout', 0.5).value
        rate = self.declare_parameter('output_rate', 50.0).value
        out_topic = self.declare_parameter('output_topic', 'tricycle_controller/cmd_vel').value
        in_topic = self.declare_parameter('input_topic', 'lolo_safety/cmd_vel_in').value
        self.estop_joint = self.declare_parameter('estop_joint', 'safety').value
        self.estop_iface = self.declare_parameter('estop_interface', 'estop_active').value

        self.value = None        # last emergency-stop reading
        self.stamp = None        # node-clock time of the last reading
        self.latched = False     # reset required
        self.cmd = None
        self.cmd_time = None
        self.last_reason = None

        if self.source == 'mock':
            self.create_subscription(DynamicJointState, 'dynamic_joint_states',
                                     self._on_dyn, 10)
        else:
            self.create_subscription(Bool, 'lolo_safety/sim_estop', self._on_sim, 10)
        self.create_subscription(TwistStamped, in_topic, self._on_cmd, 10)
        self.out = self.create_publisher(TwistStamped, out_topic, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(SafetyState, 'lolo_safety/state', latched)
        self.create_service(Trigger, 'lolo_safety/reset', self._reset)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f'motion gate: source {self.source.upper()} (no real signal), {in_topic} -> '
            f'{out_topic}. Not a certified safety function.')

    # ---- emergency-stop reading (read only) ----
    def _now(self):
        return self.get_clock().now()

    def _on_dyn(self, msg):
        for i, name in enumerate(msg.joint_names):
            if name == self.estop_joint:
                iv = msg.interface_values[i]
                if self.estop_iface in iv.interface_names:
                    self.value = iv.values[iv.interface_names.index(self.estop_iface)]
                    self.stamp = self._now()

    def _on_sim(self, msg):
        self.value = 1.0 if msg.data else 0.0
        self.stamp = self._now()

    def _on_cmd(self, msg):
        self.cmd = msg
        self.cmd_time = self._now()

    # ---- evaluation ----
    def _evaluate(self):
        """returns (valid, active, reason). Unknown or stale counts as active."""
        if self.value is None:
            return False, True, 'emergency stop state unknown'
        if (self._now() - self.stamp).nanoseconds * 1e-9 > self.timeout:
            return False, True, 'emergency stop state lost'
        if self.value > 0.5:
            return True, True, 'emergency stop active'
        return True, False, ''

    def _status(self):
        valid, active, why = self._evaluate()
        if active and self.value is not None:
            self.latched = True            # also when the state is lost after being known
        allowed = valid and not active and not self.latched
        reason = why or ('reset required after emergency stop' if self.latched else '')
        return valid, active, allowed, reason

    def _publish_state(self, valid, active, allowed, reason):
        m = SafetyState()
        m.header.stamp = self._now().to_msg()
        m.source = SafetyState.SOURCE_MOCK if self.source == 'mock' else SafetyState.SOURCE_SIM
        m.estop_active = bool(active)
        m.state_valid = bool(valid)
        m.reset_required = bool(self.latched)
        m.motion_allowed = bool(allowed)
        m.reason = reason
        self.state_pub.publish(m)

    def _tick(self):
        valid, active, allowed, reason = self._status()
        if reason != self.last_reason:
            self.last_reason = reason
            self.get_logger().warn(f'motion blocked: {reason}') if reason else \
                self.get_logger().info('motion allowed')
        self._publish_state(valid, active, allowed, reason)
        out = TwistStamped()
        out.header.stamp = self._now().to_msg()
        fresh = (self.cmd is not None and
                 (self._now() - self.cmd_time).nanoseconds * 1e-9 <= self.input_timeout)
        if allowed and fresh:
            out.header.frame_id = self.cmd.header.frame_id
            out.twist = self.cmd.twist
        self.out.publish(out)              # zero unless allowed and fresh

    def _reset(self, _req, resp):
        valid, active, allowed, reason = self._status()
        if not self.latched:
            resp.success, resp.message = False, 'no reset required'
        elif not valid or active:
            resp.success, resp.message = False, f'{reason}; not reset'
        else:
            self.latched = False
            resp.success, resp.message = True, 'reset; motion allowed again'
            self.get_logger().info(resp.message)
        return resp


def main():
    rclpy.init()
    node = MotionGate()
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
