"""joy_teleop (Step 08 Phase 2): PS4 /joy -> TeleopCommand. NOT a safety function.

Publishes intent only. enable is true only while armed, not stopped, and R2 is held.
Stale /joy, a layout that is too short, or Options pressed while armed all give zero.

Multi-robot (Phase 4): parameter robot_ids lists the robots (default [''] = one robot, names
unchanged). One PS4 drives ONE selected robot: D-pad left/right selects the previous/next
robot, only while disarmed. Selected robot gets the real command; every other robot gets a
zero command (so its mux stays supplied and nothing moves). Options arms the selected robot
only (claim through that robot's mux); switching robot needs a disarm first.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_srvs.srv import Trigger
from lolo_interfaces.msg import TeleopCommand


def shape(x, dz):
    """Dead zone with rescale: |x| <= dz gives 0, the rest maps to 0..1."""
    if abs(x) <= dz:
        return 0.0
    y = min((abs(x) - dz) / (1.0 - dz), 1.0)
    return y if x > 0 else -y


class JoyTeleop(Node):
    def __init__(self):
        super().__init__('joy_teleop')
        d = self.declare_parameter
        self.i_speed = d('axis_speed', 1).value
        self.i_steer = d('axis_steer', 0).value
        self.i_dpad = d('axis_dpad_y', 7).value
        self.i_dx = d('axis_dpad_x', 6).value        # D-pad X: robot selection (multi-robot)
        self.s_dx = d('sign_dpad_x', 1.0).value      # derived: D-pad left = +1 in /joy
        self.s_speed = d('sign_speed', 1.0).value
        self.s_steer = d('sign_steer', 1.0).value
        self.s_dpad = d('sign_dpad', 1.0).value
        self.b_enable = d('button_enable', 0).value
        self.b_stop = d('button_stop', 1).value
        self.b_slow = d('button_slow', 4).value
        self.b_normal = d('button_normal', 5).value
        self.b_arm = d('button_arm', 9).value
        self.dz = d('deadzone', 0.10).value
        self.thr = d('dpad_threshold', 0.5).value
        self.timeout = d('joy_timeout', 0.3).value
        rate = d('publish_rate', 20.0).value
        self.ids = list(d('robot_ids', ['']).value) or ['']
        self.sel = 0
        self.dx_active = False

        self.armed = False
        self.stop_latched = False
        self.slow = True          # start in slow mode
        self.prev = []
        self.joy = None
        self.last_rx = None
        self.layout_ok = True

        self.pending = False
        self.pubs = {r: self.create_publisher(TeleopCommand, self.nm(r, 'lolo_teleop/ps4/cmd'), 10)
                     for r in self.ids}
        self.claim_cli = {r: self.create_client(Trigger, self.nm(r, 'lolo_teleop/claim_ps4'))
                          for r in self.ids}
        self.release_cli = {r: self.create_client(Trigger, self.nm(r, 'lolo_teleop/release_ps4'))
                            for r in self.ids}
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_timer(1.0 / rate, self.tick)
        where = f' Robot: {self.rid or "(single)"}. D-pad left/right selects.' if len(self.ids) > 1 else ''
        self.get_logger().info(f'joy_teleop ready: disarmed, slow mode. Options arms.{where}')

    @staticmethod
    def nm(rid, base):
        """Name of a robot's interface: /<rid>/<base>, or <base> for a single robot."""
        return f'/{rid}/{base}' if rid else base

    @property
    def rid(self):
        return self.ids[self.sel]

    def on_joy(self, msg):
        need_axes = max(self.i_speed, self.i_steer, self.i_dpad,
                        self.i_dx if len(self.ids) > 1 else 0) + 1
        need_btns = max(self.b_enable, self.b_stop, self.b_slow, self.b_normal, self.b_arm) + 1
        if len(msg.axes) < need_axes or len(msg.buttons) < need_btns:
            if self.layout_ok:
                self.get_logger().error(
                    f'/joy too short ({len(msg.axes)} axes, {len(msg.buttons)} buttons): '
                    f'need {need_axes} and {need_btns}. Output stays zero.')
            self.layout_ok = False
            return                      # last_rx is not updated, so this counts as stale
        self.layout_ok = True
        self.joy = msg
        self.last_rx = self.get_clock().now()
        b = msg.buttons
        if not self.prev:
            self.prev = list(b)         # no edges from buttons already held at start
        prev = self.prev

        def rising(i):
            return bool(b[i]) and not (i < len(prev) and prev[i])

        if rising(self.b_slow):
            self.slow = True
        if rising(self.b_normal):
            self.slow = False
        if rising(self.b_stop):
            self.stop_latched = True
            self.get_logger().warn('STOP latched (Circle). Press Options to re-arm '
                                   '(twice if already armed).')
        if rising(self.b_arm):
            self.toggle_arm(msg)
        if len(self.ids) > 1:
            self.select(self.s_dx * msg.axes[self.i_dx])
        self.prev = list(b)

    def select(self, dx):
        """D-pad X edge: left = previous robot, right = next. Only while disarmed."""
        if abs(dx) <= self.thr:
            self.dx_active = False
            return
        if self.dx_active:
            return                      # one step per press
        self.dx_active = True
        if self.armed or self.pending:
            self.get_logger().warn(f'Robot stays {self.rid}: disarm (Options) before selecting another.')
            return
        self.sel = (self.sel + (-1 if dx > 0 else 1)) % len(self.ids)
        self.get_logger().info(f'Selected robot {self.rid} ({self.sel + 1} of {len(self.ids)}). '
                               'Options arms it.')

    def toggle_arm(self, msg):
        if self.armed:
            self.armed = False
            self.release()
            self.get_logger().info('Disarmed (Options).')
            return
        if self.pending:
            return
        moving = (shape(self.s_speed * msg.axes[self.i_speed], self.dz) != 0.0
                  or shape(self.s_steer * msg.axes[self.i_steer], self.dz) != 0.0
                  or abs(msg.axes[self.i_dpad]) > self.thr)
        if moving or msg.buttons[self.b_enable]:
            self.get_logger().warn('Arm refused: centre the sticks, release R2 and D-pad.')
            return
        if not self.claim_cli[self.rid].service_is_ready():
            self.get_logger().warn(f'Arm refused: teleop_mux of {self.rid or "the robot"} is not running.')
            return
        self.pending = True
        self.claim_cli[self.rid].call_async(Trigger.Request()).add_done_callback(self.on_claim)

    def on_claim(self, fut):
        self.pending = False
        r = fut.result()
        if r.success:
            self.armed = True
            self.stop_latched = False
            self.get_logger().info(f'Armed {self.rid or "robot"} (Options). Hold R2 to move.')
        else:
            self.get_logger().warn(f'Arm refused by mux: {r.message}')

    def release(self):
        cli = self.release_cli[self.rid]
        if cli.service_is_ready():
            cli.call_async(Trigger.Request())

    def zero_others(self, stamp):
        """Plain zero command to every robot that is not selected (keeps its mux supplied)."""
        for r, pub in self.pubs.items():
            if r != self.rid:
                z = TeleopCommand()
                z.header.stamp = stamp
                z.slow = True
                pub.publish(z)

    def tick(self):
        now = self.get_clock().now()
        cmd = TeleopCommand()
        cmd.header.stamp = now.to_msg()
        cmd.slow = self.slow
        cmd.stop_request = self.stop_latched
        self.zero_others(cmd.header.stamp)
        stale = (self.last_rx is None
                 or (now - self.last_rx).nanoseconds * 1e-9 > self.timeout)
        if stale:
            if self.armed:
                self.armed = False
                self.release()
                self.get_logger().warn('/joy stale: zero command, disarmed.')
            self.pubs[self.rid].publish(cmd)    # enable false, all zero
            return
        j = self.joy
        cmd.enable = self.armed and not self.stop_latched and bool(j.buttons[self.b_enable])
        if cmd.enable:
            cmd.speed = float(shape(self.s_speed * j.axes[self.i_speed], self.dz))
            cmd.steer = float(shape(self.s_steer * j.axes[self.i_steer], self.dz))
            dp = self.s_dpad * j.axes[self.i_dpad]
            cmd.lift = 1 if dp > self.thr else (-1 if dp < -self.thr else 0)
        self.pubs[self.rid].publish(cmd)


def main():
    rclpy.init()
    node = JoyTeleop()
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
