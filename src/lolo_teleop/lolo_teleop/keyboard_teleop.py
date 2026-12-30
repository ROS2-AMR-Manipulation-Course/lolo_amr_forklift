"""keyboard_teleop (Step 08 Phase 4). NOT a safety function.

Reads raw keys from the terminal and publishes TeleopCommand intent to the mux.
A terminal gives no key-release event, so every drive, steer and lift key counts as
"alive" for hold_window seconds after its last press (key repeat keeps it alive).
The node must run in a real terminal with focus; without key input the robot stops.
"""
import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from lolo_interfaces.msg import TeleopCommand

HELP = """
LOLO keyboard teleop. NOT a safety function. The terminal must have focus.

  e            claim control (the mux must be running; refused if the PS4 owns it)
  w / s        forward / reverse        (hold)
  a / d        steer left / right       (hold; the wheel returns to straight)
  + / -        speed step up / down
  Up / Down    fork up / down           (hold; release stops within the hold window)
  x            fork stop
  space        stop (zero drive, cancel lift)
  q            release control and quit
  Ctrl-C       zero command, release, quit
"""


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')
        d = self.declare_parameter
        self.hold = d('hold_window', 0.7).value          # s a key stays alive
        self.levels = list(d('speed_levels', [0.2, 0.4, 0.6, 0.8, 1.0]).value)
        self.level = int(d('start_level', 0).value)      # start at the lowest step
        self.rate = d('rate', 20.0).value
        if not self.levels or any(not 0.0 < x <= 1.0 for x in self.levels):
            raise ValueError('speed_levels must be in (0, 1]')
        self.level = max(0, min(self.level, len(self.levels) - 1))

        self.val = {'drive': 0, 'steer': 0, 'lift': 0}
        self.until = {'drive': 0.0, 'steer': 0.0, 'lift': 0.0}
        self.stop_until = 0.0
        self.owner = 'none'
        self.quit = False
        self.pending = False

        self.pub = self.create_publisher(TeleopCommand, 'lolo_teleop/keyboard/cmd', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'lolo_teleop/state', self.on_state, latched)
        self.claim_cli = self.create_client(Trigger, 'lolo_teleop/claim_keyboard')
        self.release_cli = self.create_client(Trigger, 'lolo_teleop/release_keyboard')

    # ---- ROS side ----
    def on_state(self, msg):
        for part in msg.data.split():
            if part.startswith('owner='):
                self.owner = part[6:]

    def say(self, text):
        sys.stdout.write(f'\r\n{text}\r\n')
        sys.stdout.flush()

    def claim(self):
        if self.pending:
            return
        if not self.claim_cli.service_is_ready():
            self.say('Claim failed: teleop_mux is not running.')
            return
        self.pending = True
        self.claim_cli.call_async(Trigger.Request()).add_done_callback(self.on_claim)

    def on_claim(self, fut):
        self.pending = False
        r = fut.result()
        self.say(f'Claim: {r.message}')

    def release(self):
        if self.release_cli.service_is_ready():
            self.release_cli.call_async(Trigger.Request())

    def publish(self, now):
        cmd = TeleopCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        alive = {k: now < self.until[k] for k in self.val}
        cmd.speed = float(self.val['drive'] * self.levels[self.level]) if alive['drive'] else 0.0
        cmd.steer = float(self.val['steer']) if alive['steer'] else 0.0
        cmd.lift = int(self.val['lift']) if alive['lift'] else 0
        cmd.enable = self.owner == 'keyboard'
        cmd.stop_request = now < self.stop_until
        cmd.slow = False
        self.pub.publish(cmd)

    # ---- keys ----
    def set_key(self, name, value, now):
        self.val[name] = value
        self.until[name] = now + self.hold

    def on_key(self, key, now):
        if key == 'e':
            self.claim()
        elif key == 'q':
            self.quit = True
        elif key == 'w':
            self.set_key('drive', 1, now)
        elif key == 's':
            self.set_key('drive', -1, now)
        elif key == 'a':
            self.set_key('steer', 1, now)       # left is positive (ROS yaw)
        elif key == 'd':
            self.set_key('steer', -1, now)
        elif key in ('+', '='):
            self.level = min(self.level + 1, len(self.levels) - 1)
        elif key in ('-', '_'):
            self.level = max(self.level - 1, 0)
        elif key == 'UP':
            self.set_key('lift', 1, now)
        elif key == 'DOWN':
            self.set_key('lift', -1, now)
        elif key == 'x':
            self.until['lift'] = 0.0
        elif key == ' ':
            for k in self.until:
                self.until[k] = 0.0
            self.stop_until = now + 0.5

    @staticmethod
    def parse(data):
        """bytes -> key names. Arrow keys arrive as ESC [ A/B (or ESC O A/B). A lone ESC
        and every other escape sequence are ignored."""
        keys = []
        i = 0
        while i < len(data):
            b = data[i]
            if b == 0x1b:
                if i + 2 < len(data) + 0 and data[i + 1] in (0x5b, 0x4f):
                    final = data[i + 2]
                    if final == 0x41:
                        keys.append('UP')
                    elif final == 0x42:
                        keys.append('DOWN')
                    elif data[i + 1] == 0x5b and not 0x40 <= final <= 0x7e:
                        # longer CSI sequence: skip to its final byte
                        j = i + 2
                        while j < len(data) and not 0x40 <= data[j] <= 0x7e:
                            j += 1
                        i = j + 1
                        continue
                    i += 3
                    continue
                i += 1
                continue
            keys.append(chr(b))
            i += 1
        return keys

    def status(self, now):
        a = {k: ('+' if self.val[k] > 0 else '-') if now < self.until[k] and self.val[k] else '0'
             for k in self.val}
        sys.stdout.write(
            f'\r owner={self.owner:<8} step={self.level + 1}/{len(self.levels)} '
            f'drive={a["drive"]} steer={a["steer"]} lift={a["lift"]}   ')
        sys.stdout.flush()

    # ---- loop ----
    def run(self):
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        sys.stdout.write(HELP.replace('\n', '\r\n'))
        try:
            tty.setcbreak(fd)                    # Ctrl-C still raises KeyboardInterrupt
            period = 1.0 / self.rate
            next_pub = time.monotonic()
            next_status = 0.0
            while rclpy.ok() and not self.quit:
                rclpy.spin_once(self, timeout_sec=0.0)
                now = time.monotonic()
                while select.select([fd], [], [], 0)[0]:
                    data = os.read(fd, 64)
                    if not data:
                        self.quit = True         # terminal closed
                        break
                    for k in self.parse(data):
                        self.on_key(k, now)
                if now >= next_pub:
                    self.publish(now)
                    next_pub = now + period
                if now >= next_status:
                    self.status(now)
                    next_status = now + 0.2
                time.sleep(0.005)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)

    def shutdown_sequence(self):
        """Zero command, release the mux, give both a moment to leave."""
        for k in self.until:
            self.until[k] = 0.0
        try:
            for _ in range(3):
                cmd = TeleopCommand()
                cmd.header.stamp = self.get_clock().now().to_msg()
                cmd.enable = False
                self.pub.publish(cmd)
            self.release()
            end = time.monotonic() + 0.3
            while time.monotonic() < end and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
        except Exception:
            pass


def main():
    if not sys.stdin.isatty():
        print('keyboard_teleop needs an interactive terminal (stdin is not a TTY).')
        sys.exit(1)
    rclpy.init()
    node = KeyboardTeleop()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_sequence()
        print('\r\nkeyboard_teleop stopped: zero command sent, control released.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
