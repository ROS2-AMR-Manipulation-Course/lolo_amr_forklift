"""teleop_mux (Step 08 Phase 3). NOT a safety function.

One owner at a time (keyboard or ps4). Converts normalised intent to a TwistStamped on
/lolo_safety/cmd_vel_in (stamp 0: the gate and controller use their own clocks) and to
lift goals for the lift supervisor. Stale, disabled or stopped input gives zero.
The mux never sends angular.z != 0 with linear.x == 0 (the controller would spin).

Navigation input (Step 12 N2): TwistStamped on lolo_teleop/nav/cmd_vel is passed through only while no
manual source owns control. Manual always wins: a claim or a manual stop request BLOCKS navigation, and it
stays blocked (also after release) until the lolo_teleop/resume_nav service is called. This does not cancel
the Nav2 goal, so resume_nav continues a goal that is still active.
"""
import math
from functools import partial

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from lolo_interfaces.action import SetLiftHeight
from lolo_interfaces.msg import TeleopCommand

SOURCES = ('keyboard', 'ps4')


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class TeleopMux(Node):
    def __init__(self):
        super().__init__('teleop_mux')
        d = self.declare_parameter
        self.wheelbase = d('wheelbase', 0.804).value        # PROVISIONAL, as the controller
        self.v_normal = d('speed_normal', 0.30).value       # m/s PROVISIONAL
        self.v_slow = d('speed_slow', 0.10).value           # m/s PROVISIONAL
        self.accel = d('acceleration', 0.3).value           # m/s2 (controller value)
        self.decel = d('deceleration', 0.5).value           # m/s2 (controller value)
        self.steer_max = d('steer_max', 1.309).value        # rad, 75 degrees
        self.steer_rate = d('steer_rate', 0.6).value        # rad/s
        self.cmd_timeout = d('cmd_timeout', 0.3).value      # s
        self.release_after = d('release_after', 1.0).value  # s stale before owner is released
        self.h_min = d('fork_height_min', 0.045).value      # m PROVISIONAL
        self.h_max = d('fork_height_max', 2.045).value      # m PROVISIONAL
        out_topic = d('output_topic', 'lolo_safety/cmd_vel_in').value
        rate = d('rate', 50.0).value
        self.nav_timeout = d('nav_timeout', 0.3).value      # s
        if (self.wheelbase <= 0.0 or self.v_slow <= 0.0 or self.v_normal < self.v_slow
                or self.accel <= 0.0 or self.decel <= 0.0
                or not 0.0 < self.steer_max < math.pi / 2 or self.steer_rate <= 0.0):
            raise ValueError('invalid teleop_mux parameters')

        self.owner = None
        self.cmd = {s: None for s in SOURCES}
        self.rx = {s: None for s in SOURCES}
        self.stale_since = None
        self.v = 0.0
        self.alpha = 0.0
        self.reason = ''
        self.lift_dir = 0
        self.lift_block = 0
        self.lift_handle = None
        self.lift_token = 0
        self.nav_cmd = None
        self.nav_rx = None
        self.nav_blocked = False
        self.last_tick = self.get_clock().now()
        self.last_active = self.last_tick

        for s in SOURCES:
            self.create_subscription(TeleopCommand, f'lolo_teleop/{s}/cmd',
                                     partial(self.on_cmd, s), 10)
            self.create_service(Trigger, f'lolo_teleop/claim_{s}', partial(self.on_claim, s))
            self.create_service(Trigger, f'lolo_teleop/release_{s}', partial(self.on_release, s))
        self.create_subscription(TwistStamped, 'lolo_teleop/nav/cmd_vel', self.on_nav, 10)
        self.create_service(Trigger, 'lolo_teleop/resume_nav', self.on_resume_nav)
        self.out = self.create_publisher(TwistStamped, out_topic, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, 'lolo_teleop/state', latched)
        self.lift_client = ActionClient(self, SetLiftHeight, 'lift_supervisor/set_fork_height')
        self.publish_state()
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f'teleop_mux: {out_topic}, owner none. Not a safety function.')

    # ---- inputs ----
    def on_cmd(self, src, msg):
        self.cmd[src] = msg
        self.rx[src] = self.get_clock().now()

    def fresh(self, src):
        if self.rx[src] is None:
            return False
        return (self.get_clock().now() - self.rx[src]).nanoseconds * 1e-9 <= self.cmd_timeout

    # ---- navigation input ----
    def on_nav(self, msg):
        self.nav_cmd = msg
        self.nav_rx = self.get_clock().now()
        if self.nav_blocked and (msg.twist.linear.x or msg.twist.angular.z):
            self.get_logger().warn('navigation is BLOCKED by manual control: call lolo_teleop/resume_nav',
                                   throttle_duration_sec=5.0)

    def nav_fresh(self):
        if self.nav_rx is None:
            return False
        return (self.get_clock().now() - self.nav_rx).nanoseconds * 1e-9 <= self.nav_timeout

    def block_nav(self, why):
        if not self.nav_blocked:
            self.nav_blocked = True
            self.get_logger().info(f'navigation blocked ({why})')
            self.publish_state()

    def on_resume_nav(self, _req, resp):
        if self.owner is not None:
            resp.success, resp.message = False, f'refused: {self.owner} owns control'
        elif any(self.fresh(s) and self.cmd[s].stop_request for s in SOURCES):
            resp.success, resp.message = False, 'refused: a manual stop request is active'
        else:
            self.nav_blocked = False
            self.nav_cmd = self.nav_rx = None     # only commands sent after the resume count
            self.get_logger().info('navigation resumed')
            self.publish_state()
            resp.success, resp.message = True, 'navigation resumed'
        return resp

    # ---- ownership ----
    def set_owner(self, src, why):
        self.owner = src
        self.stale_since = None
        self.get_logger().info(f'owner: {src or "none"} ({why})')
        self.publish_state()

    def publish_state(self):
        m = String()
        m.data = (f'owner={self.owner or "none"} reason={self.reason or "-"} '
                  f'nav={"blocked" if self.nav_blocked else "allowed"}')
        self.state_pub.publish(m)

    def on_claim(self, src, _req, resp):
        c = self.cmd[src]
        if self.owner == src:
            resp.success, resp.message = True, 'already the owner'
        elif self.owner is not None:
            resp.success, resp.message = False, f'refused: {self.owner} owns control'
        elif not self.fresh(src):
            resp.success, resp.message = False, 'refused: no fresh command from this source'
        elif c.speed != 0.0 or c.steer != 0.0 or c.lift != 0:
            resp.success, resp.message = False, 'refused: inputs not at zero'
        elif abs(self.v) > 1e-3 or abs(self.alpha) > 1e-3:
            resp.success, resp.message = False, 'refused: robot still settling'
        else:
            self.block_nav(f'{src} claimed control')
            self.set_owner(src, 'claimed')
            resp.success, resp.message = True, 'claimed'
        return resp

    def on_release(self, src, _req, resp):
        if self.owner != src:
            resp.success, resp.message = False, 'not the owner'
        else:
            self.set_owner(None, 'released')
            resp.success, resp.message = True, 'released'
        return resp

    # ---- main loop ----
    def tick(self):
        now = self.get_clock().now()
        dt = clamp((now - self.last_tick).nanoseconds * 1e-9, 0.0, 0.1)
        self.last_tick = now

        if any(self.fresh(s) and self.cmd[s].stop_request for s in SOURCES):
            self.block_nav('manual stop request')

        cmd = None
        reason = ''
        if self.owner is not None:
            if self.fresh(self.owner):
                cmd = self.cmd[self.owner]
                self.stale_since = None
            else:
                reason = 'owner command stale'
                if self.stale_since is None:
                    self.stale_since = now
                if (now - self.stale_since).nanoseconds * 1e-9 > self.release_after:
                    self.set_owner(None, 'owner stale')
        active = False
        if cmd is not None:
            if cmd.stop_request:
                reason = 'stop request'
            elif not cmd.enable:
                reason = 'enable released'
            else:
                active = True
        if reason != self.reason:
            self.reason = reason
            self.publish_state()

        if active:
            vmax = self.v_slow if cmd.slow else self.v_normal
            target_v = clamp(float(cmd.speed), -1.0, 1.0) * vmax
            target_a = clamp(float(cmd.steer), -1.0, 1.0) * self.steer_max
            want_lift = int(clamp(cmd.lift, -1, 1))
        else:
            target_v, target_a, want_lift = 0.0, 0.0, 0

        self.v = self.ramp(self.v, target_v, dt)
        step = self.steer_rate * dt
        self.alpha += clamp(target_a - self.alpha, -step, step)
        self.update_lift(want_lift)

        # Navigation passes through only with no owner, not blocked, and the manual ramp at rest.
        if (self.owner is None and not self.nav_blocked and self.nav_fresh()
                and self.v == 0.0 and abs(self.alpha) <= 1e-6):
            out = TwistStamped()              # stamp 0 on purpose
            out.twist.linear.x = self.nav_cmd.twist.linear.x
            if out.twist.linear.x != 0.0:     # same spin guard as for manual input
                out.twist.angular.z = self.nav_cmd.twist.angular.z
            self.out.publish(out)
            self.last_active = now            # a following silence still publishes zero for 1 s
            return

        moving = self.v != 0.0 or abs(self.alpha) > 1e-6
        if self.owner is not None or moving:
            self.last_active = now
        if (self.owner is not None or moving
                or (now - self.last_active).nanoseconds * 1e-9 < 1.0):
            out = TwistStamped()              # stamp 0 on purpose
            out.twist.linear.x = self.v
            if self.v != 0.0:                 # spin guard: never angular.z with linear.x == 0
                out.twist.angular.z = self.v * math.tan(self.alpha) / self.wheelbase
            self.out.publish(out)

    def ramp(self, v, target, dt):
        if target == v:
            return v
        accelerating = abs(target) > abs(v) and target * v >= 0.0
        step = (self.accel if accelerating else self.decel) * dt
        return v + clamp(target - v, -step, step)

    # ---- lift (needs lift_supervisor:=true) ----
    def update_lift(self, want):
        if want == 0:
            self.lift_block = 0
        if want != 0 and want == self.lift_block:
            want = 0
        if want == self.lift_dir:
            return
        self.cancel_lift()
        if want == 0:
            return
        if not self.lift_client.server_is_ready():
            self.get_logger().warn('lift supervisor not available: lift command ignored',
                                   throttle_duration_sec=2.0)
            return
        goal = SetLiftHeight.Goal()
        goal.fork_height = float(self.h_max if want > 0 else self.h_min)
        goal.max_speed = 0.0                  # supervisor default
        self.lift_dir = want
        token = self.lift_token
        self.lift_client.send_goal_async(goal).add_done_callback(
            partial(self.on_goal_resp, token, want))

    def cancel_lift(self):
        self.lift_token += 1                  # callbacks of older goals become stale
        self.lift_dir = 0
        if self.lift_handle is not None:
            self.lift_handle.cancel_goal_async()
            self.lift_handle = None

    def on_goal_resp(self, token, dirn, fut):
        h = fut.result()
        if not h.accepted:
            if token == self.lift_token:
                self.lift_dir, self.lift_block = 0, dirn
                self.get_logger().warn('lift goal rejected')
            return
        if token != self.lift_token:
            h.cancel_goal_async()
            return
        self.lift_handle = h
        h.get_result_async().add_done_callback(partial(self.on_lift_done, token, dirn))

    def on_lift_done(self, token, dirn, _fut):
        if token == self.lift_token:          # finished or aborted while still wanted
            self.lift_handle = None
            self.lift_dir, self.lift_block = 0, dirn


def main():
    rclpy.init()
    node = TeleopMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cancel_lift()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
