#!/usr/bin/env python3
"""Start-up check (Step 07 Phase 3): after the controllers are active and with NO
command sent, nothing may move. Works with MOCK and with Gazebo.
Usage: startup_check.py [--sim]   (--sim: simulation time, Gazebo)
Not a safety function; it describes the simulation / mock behaviour only.
"""
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

results = []


def check(name, ok, info=''):
    results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {info}", flush=True)


def main():
    rclpy.init()
    n = Node('startup_check', parameter_overrides=[
        Parameter('use_sim_time', value='--sim' in sys.argv)])
    first, last, vmax, odom, lift = {}, {}, {}, [], []
    def js(m):
        for nm, p, v in zip(m.name, m.position, m.velocity):
            first.setdefault(nm, p)
            last[nm] = p
            vmax[nm] = max(vmax.get(nm, 0.0), abs(v))
    n.create_subscription(JointState, '/joint_states', js, 50)
    n.create_subscription(Odometry, '/tricycle_controller/odom',
                          lambda m: odom.append(m.pose.pose.position.x), 50)
    n.create_subscription(String, '/lift_supervisor/state', lambda m: lift.append(m.data),
                          QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cli = n.create_client(ListControllers, '/controller_manager/list_controllers')
    check('controller_manager reachable', cli.wait_for_service(timeout_sec=30.0))
    f = cli.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(n, f, timeout_sec=10.0)
    st = {c.name: c.state for c in f.result().controller}
    check('controllers active', all(st.get(c) == 'active' for c in (
        'joint_state_broadcaster', 'tricycle_controller', 'fork_controller')), str(st))
    first.clear(); last.clear(); vmax.clear(); odom.clear()
    end = time.time() + 10.0
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.02)
    check('six joints reported', len(first) >= 6, ', '.join(sorted(first)))
    worst_p = max(abs(last[k] - first[k]) for k in first)
    worst_v = max(vmax.values())
    check('no joint moves for 10 s without a command', worst_p < 1e-4 and worst_v < 1e-4,
          f'largest position change {worst_p:.6f}, largest |velocity| {worst_v:.6f}')
    check('odometry does not change', not odom or max(odom) - min(odom) < 1e-4,
          f'{len(odom)} messages')
    if lift:
        check('lift supervisor starts IDLE', lift[-1] == 'IDLE', lift[-1])
    n.destroy_node()
    rclpy.shutdown()
    bad = results.count(False)
    print(f'{len(results) - bad} of {len(results)} checks passed')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
