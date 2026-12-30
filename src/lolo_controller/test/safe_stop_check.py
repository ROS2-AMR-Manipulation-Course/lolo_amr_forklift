#!/usr/bin/env python3
"""Safe-stop check (Step 07 Phase 3). Works with MOCK (default) and Gazebo (--sim).
Needs the lift supervisor running. With MOCK it re-activates the controllers at the end;
in Gazebo it does not (known crash, see below) and leaves them deactivated.
Not an emergency stop and not a safety function.
"""
import subprocess
import sys
import time

import rclpy
from control_msgs.action import SingleJointPosition
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import TwistStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

results = []


def check(name, ok, info=''):
    results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {info}", flush=True)


def main():
    sim = '--sim' in sys.argv
    rclpy.init()
    n = Node('safe_stop_check', parameter_overrides=[Parameter('use_sim_time', value=sim)])
    wheel = [None]
    def js(m):
        if 'drive_wheel_joint' in m.name:
            wheel[0] = m.velocity[m.name.index('drive_wheel_joint')]
    n.create_subscription(JointState, '/joint_states', js, 20)
    pub = n.create_publisher(TwistStamped, '/tricycle_controller/cmd_vel', 10)
    lc = n.create_client(ListControllers, '/controller_manager/list_controllers')
    sw = n.create_client(SwitchController, '/controller_manager/switch_controller')
    ac = ActionClient(n, SingleJointPosition, '/lift_supervisor/set_height')

    def spin(sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.02)

    def states():
        f = lc.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(n, f, timeout_sec=10.0)
        return {c.name: c.state for c in f.result().controller}

    def drive(v, sec):
        end = time.time() + sec
        while time.time() < end:
            m = TwistStamped()
            m.header.stamp = n.get_clock().now().to_msg()
            m.twist.linear.x = v
            pub.publish(m)
            rclpy.spin_once(n, timeout_sec=0.05)

    def safe_stop(*args):
        # run in a thread-free way: spin while the helper runs
        p = subprocess.Popen(['ros2', 'run', 'lolo_controller', 'safe_stop.py'] +
                             (['--sim'] if sim else []) + list(args),
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        while p.poll() is None:
            rclpy.spin_once(n, timeout_sec=0.05)
        return p.returncode, p.stdout.read().strip().replace('\n', ' | ')

    check('services', lc.wait_for_service(30.0) and sw.wait_for_service(30.0)
          and ac.wait_for_server(30.0))
    spin(1.0)
    # 1. refuses to deactivate while the lift moves
    g = SingleJointPosition.Goal()
    g.position = 0.3
    fut = ac.send_goal_async(g)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
    gh = fut.result()
    spin(2.0)
    code, out = safe_stop()
    st = states()
    check('lift moving: safe stop refuses to deactivate', code == 4 and st['fork_controller'] == 'active',
          f'exit {code}; {out}')
    cf = gh.cancel_goal_async()
    rclpy.spin_until_future_complete(n, cf, timeout_sec=10.0)
    spin(1.5)
    # 2. drive, then safe stop
    drive(0.3, 3.0)
    code, out = safe_stop()
    st = states()
    check('safe stop: wheel stopped, controllers deactivated', code == 0 and abs(wheel[0] or 0) < 0.05
          and all(st[c] != 'active' for c in ('tricycle_controller', 'fork_controller',
                                              'joint_state_broadcaster')), f'exit {code}; {out}; {st}')
    # 3. restore. KNOWN ISSUE: in Gazebo, re-activating tricycle_controller crashes the
    # simulation (segmentation fault in TricycleController::update; installed
    # ros2_controllers 4.42.1 with gz_ros2_control 1.2.20). Not done with --sim.
    if sim:
        print('[INFO] re-activation skipped in Gazebo (known crash); restart the simulation')
    else:
        q = SwitchController.Request()
        q.activate_controllers = ['joint_state_broadcaster', 'tricycle_controller',
                                  'fork_controller']
        q.strictness = SwitchController.Request.BEST_EFFORT
        f = sw.call_async(q)
        rclpy.spin_until_future_complete(n, f, timeout_sec=30.0)
        spin(1.0)
        st = states()
        check('controllers can be re-activated (mock)', all(st[c] == 'active' for c in (
            'tricycle_controller', 'fork_controller', 'joint_state_broadcaster')), str(st))
        spin(3.0)
        check('after re-activation nothing moves', abs(wheel[0] or 0) < 1e-3,
              f'{wheel[0]:.5f} rad/s')
    n.destroy_node()
    rclpy.shutdown()
    bad = results.count(False)
    print(f'{len(results) - bad} of {len(results)} checks passed')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
