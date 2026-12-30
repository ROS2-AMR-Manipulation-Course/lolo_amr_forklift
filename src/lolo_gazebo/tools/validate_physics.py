#!/usr/bin/env python3
"""Step 06B simulation tests (docs/03_GAZEBO.md Part 5).

Needs a running robot_sim.launch.py with the same ROS_DOMAIN_ID and
GZ_PARTITION. SIMULATION ONLY: it commands the robot to move.

  python3 validate_physics.py [--robot-id lolo_01] <world_name> <test> [<test> ...]

--robot-id (Phase 5, multi-robot): topics, TF frames and the Gazebo model name use the robot id
(/lolo_01/joint_states, lolo_01/odom, model lolo_01). Without it nothing changes. Gazebo reports
link poses by bare name, so the link-based tests (fork tip, pallet) are only valid with ONE
robot in the world; the drive tests (D*) use model poses and work with several.

Ground truth comes from Gazebo poses, never from controller odometry.
"""
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectoryPoint

WHEELBASE, R_DRIVE = 0.804, 0.105
TINE_TOP_LOWERED = 0.045          # m above floor at mast_lift_joint = 0
FORK_TIP_X = -1.264
LIFT_JOINTS = ('mast_lift_joint', 'fork_carriage_joint')   # always the same command
CARRIAGE_STOP = -0.005            # physics hard stop


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw*bw - ax*bx - ay*by - az*bz, aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx, aw*bz + ax*by - ay*bx + az*bw)


def rotate(q, v):
    w = quat_mul(quat_mul(q, (0.0,) + tuple(v)), (q[0], -q[1], -q[2], -q[3]))
    return w[1:]


def compose(a, b):
    """Pose = (xyz, quaternion wxyz)."""
    p = rotate(a[1], b[0])
    return (tuple(a[0][i] + p[i] for i in range(3)), quat_mul(a[1], b[1]))


def rpy(q):
    w, x, y, z = q
    return (math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)),
            math.asin(max(-1.0, min(1.0, 2*(w*y - z*x)))),
            math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Harness(Node):
    def __init__(self, world, rid=''):
        # tf2 listeners subscribe to the absolute /tf: remap it into the robot namespace
        remap = ['--ros-args', '-r', f'/tf:=/{rid}/tf', '-r', f'/tf_static:=/{rid}/tf_static'] if rid else None
        super().__init__('lolo_validate', cli_args=remap, parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.world = world
        self.rid, self.m = rid, (rid or 'lolo')          # robot id, Gazebo model name
        ns = self.ns = f'/{rid}' if rid else ''
        self.fpre = f'{rid}/' if rid else ''
        self.joints, self.effort, self.odom, self.tf_pairs = {}, {}, None, set()
        self.poses, self.sim_t, self.max_stage_gap = {}, 0.0, 0.0
        self.min_carriage = 0.0
        self.record = None
        self.lock = threading.Lock()
        self.cmd = self.create_publisher(TwistStamped, f'{ns}/tricycle_controller/cmd_vel', 10)
        self.create_subscription(JointState, f'{ns}/joint_states', self.on_joints, 50)
        self.create_subscription(Odometry, f'{ns}/tricycle_controller/odom', self.on_odom, 20)
        self.create_subscription(TFMessage, f'{ns}/tf', self.on_tf, 100)
        self.lift = ActionClient(self, FollowJointTrajectory, f'{ns}/fork_controller/follow_joint_trajectory')
        self.gz = GzNode()
        assert self.gz.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self.on_pose)

    # --- inputs ---
    def on_joints(self, m):
        for i, name in enumerate(m.name):
            self.joints[name] = (m.position[i], m.velocity[i] if m.velocity else 0.0)
            if i < len(m.effort):
                self.effort[name] = m.effort[i]
        if 'mast_lift_joint' in self.joints and 'fork_carriage_joint' in self.joints:
            gap = abs(self.joints['mast_lift_joint'][0] - self.joints['fork_carriage_joint'][0])
            self.max_stage_gap = max(self.max_stage_gap, gap)
            self.min_carriage = min(self.min_carriage, self.joints['fork_carriage_joint'][0])

    def on_odom(self, m):
        self.odom = m

    def on_tf(self, m):
        self.tf_pairs.update((t.header.frame_id, t.child_frame_id) for t in m.transforms)

    def on_pose(self, m):
        t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        found = {}
        for p in m.pose:
            q = p.orientation
            found.setdefault(p.name, ((p.position.x, p.position.y, p.position.z),
                                      (q.w, q.x, q.y, q.z)))
        with self.lock:
            self.poses.update(found)
            self.sim_t = t
            if self.record is not None and self.m in found:
                self.record.append((t, dict(self.poses)))

    # --- queries ---
    def pose(self, name):
        with self.lock:
            return self.poses[name]

    def model_state(self, name=None, poses=None):
        p, q = (poses or self.poses)[name or self.m]
        r, pi_, y = rpy(q)
        return {'x': p[0], 'y': p[1], 'z': p[2], 'roll': r, 'pitch': pi_, 'yaw': y}

    def link_world(self, link, poses=None):
        """Links are reported relative to their model."""
        d = poses or self.poses
        return compose(d[self.m], d[link])

    def tine_point_world(self, x=-0.7, poses=None):
        """Point on the tine top surface, centred, in world coordinates."""
        return compose(self.link_world('fork_carriage_link', poses), ((x, 0.0, -0.06135), (1, 0, 0, 0)))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds, cmd=None, until=None):
        """Wait in simulation time. cmd: (v, omega) published at about 50 Hz."""
        start, last, wall = self.now(), -1.0, time.time()
        while self.now() - start < seconds:
            rclpy.spin_once(self, timeout_sec=0.005)
            if cmd is not None and self.now() - last >= 0.02:
                self.drive(*cmd)
                last = self.now()
            if until and until():
                return True
            if time.time() - wall > seconds * 4 + 60:
                raise RuntimeError('simulation is not advancing')
        return False

    def drive(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd.publish(m)

    def stop(self, settle=3.0):
        self.spin_for(settle, cmd=(0.0, 0.0))

    def wait_ready(self):
        end = time.time() + 90
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.now() > 0 and len(self.joints) >= 6 and self.m in self.poses
                    and self.odom and self.cmd.get_subscription_count() > 0):
                assert self.lift.wait_for_server(timeout_sec=20)
                return
        raise RuntimeError('robot or controllers not ready')

    # --- lift ---
    def lift_time(self, target):
        d = max(abs(target - self.joints[j][0]) for j in LIFT_JOINTS)
        return max(1.7 * d / 0.05, math.sqrt(6 * d / 0.1), 1.0)

    def lift_goal(self, target, duration=None):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(LIFT_JOINTS)
        t = duration or self.lift_time(target)
        point = JointTrajectoryPoint(positions=[float(target)] * 2, velocities=[0.0] * 2)
        point.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        goal.trajectory.points = [point]
        future = self.lift.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=20)
        return future.result(), t

    def lift_to(self, target, settle=1.5):
        """Returns (error_code, peak mast speed)."""
        handle, t = self.lift_goal(target)
        if handle is None or not handle.accepted:
            return 'rejected', 0.0
        result = handle.get_result_async()
        peak = [0.0]

        def done():
            peak[0] = max(peak[0], abs(self.joints['mast_lift_joint'][1]))
            return result.done()

        self.spin_for(t + 20, until=done)
        self.spin_for(settle)
        return (result.result().result.error_code if result.done() else 'timeout'), peak[0]

    # --- pallets (test objects) ---
    def gz_service(self, args):
        return subprocess.run(['gz', 'service'] + args + ['--timeout', '15000'],
                              capture_output=True, text=True, timeout=40).stdout

    def spawn_model(self, model, name, x, y, z=0.0, yaw=0.0):
        share = Path(__file__).resolve().parents[1] / 'models' / model / 'model.sdf'
        req = (f'sdf_filename: "{share}", name: "{name}", pose: {{position: {{x: {x}, y: {y}, z: {z}}}, '
               f'orientation: {{z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}}}')
        out = self.gz_service(['-s', f'/world/{self.world}/create', '--reqtype', 'gz.msgs.EntityFactory',
                               '--reptype', 'gz.msgs.Boolean', '--req', req])
        assert 'true' in out, f'spawn failed: {out}'
        assert self.spin_until_pose(name), f'{name} has no pose'

    def spin_until_pose(self, name):
        return self.spin_for(20, until=lambda: name in self.poses)

    def remove_model(self, name):
        self.gz_service(['-s', f'/world/{self.world}/remove', '--reqtype', 'gz.msgs.Entity',
                         '--reptype', 'gz.msgs.Boolean', '--req', f'name: "{name}", type: MODEL'])
        with self.lock:
            self.poses.pop(name, None)


def report(test, ok, text):
    tag = {True: 'PASS', False: 'FAIL', None: 'INFO'}[ok]
    print(f'[{tag}] {test}: {text}', flush=True)


# --- standing ----------------------------------------------------------------
def p2(h, label='P2', seconds=60.0):
    h.stop(5.0)
    h.record = []
    h.spin_for(seconds, cmd=(0.0, 0.0))
    rec, h.record = h.record, None
    states = [h.model_state(poses=s) for _, s in rec]
    span = {k: max(s[k] for s in states) - min(s[k] for s in states) for k in states[0]}
    drift = math.hypot(states[-1]['x'] - states[0]['x'], states[-1]['y'] - states[0]['y'])
    tilt = max(max(abs(s['roll']), abs(s['pitch'])) for s in states)
    end = states[-1]
    ok = (drift < 0.005 and abs(wrap(end['yaw'] - states[0]['yaw'])) < math.radians(0.5)
          and tilt < math.radians(0.5) and span['z'] < 0.003)
    report(label, ok, f'{len(states)} samples over {rec[-1][0]-rec[0][0]:.0f} s; xy drift {drift*1000:.2f} mm; '
           f'max tilt {math.degrees(tilt):.3f} deg; z {end["z"]*1000:.2f} mm (span {span["z"]*1000:.3f} mm); '
           f'jitter span x {span["x"]*1000:.3f} mm, pitch {math.degrees(span["pitch"]):.4f} deg')
    j = {k: round(v[0], 4) for k, v in h.joints.items()}
    report(label + ' joints', None, str(j))


def p4(h):
    h.spin_for(3.0)
    states = h.get_publishers_info_by_topic(f'{h.ns}/joint_states')
    clocks = h.get_publishers_info_by_topic('/clock')
    tfs = sorted(i.node_name for i in h.get_publishers_info_by_topic(f'{h.ns}/tf'))
    static = h.count_publishers(f'{h.ns}/tf_static')
    pairs = {p for p in h.tf_pairs}
    from tf2_ros import Buffer, TransformListener
    buf = Buffer()
    TransformListener(buf, h)
    h.spin_for(4.0)
    ok_tf = all(buf.can_transform(h.fpre + 'odom', h.fpre + f, rclpy.time.Time()) for f in
                ('base_footprint', 'fork_tip_frame', 'drive_wheel_link', 'lidar_nav_frame')
                if h.fpre + f in buf.all_frames_as_yaml())
    chain = buf.can_transform(h.fpre + 'odom', h.fpre + 'fork_tip_frame', rclpy.time.Time())
    report('P4', len(states) == 1 and len(clocks) == 1 and ok_tf and chain,
           f'/joint_states publishers {[i.node_name for i in states]}; /clock publishers {len(clocks)}; '
           f'/tf publishers {tfs}; /tf_static publishers {static}; odom->fork_tip_frame {chain}; '
           f'dynamic TF edges {sorted(pairs)}')


# --- drivetrain ---------------------------------------------------------------
def d1(h):
    """Joint signs and steering range, observed while driving on the floor."""
    h.stop()
    a = h.model_state()
    h.spin_for(2.0, cmd=(0.2, 0.0))
    v_wheel = h.joints['drive_wheel_joint'][1]
    h.stop()
    b = h.model_state()
    fwd = (b['x']-a['x'])*math.cos(a['yaw']) + (b['y']-a['y'])*math.sin(a['yaw'])
    h.spin_for(3.0, cmd=(0.0, 0.3))
    s_left = h.joints['steering_joint'][0]
    h.spin_for(1.0, cmd=(0.0, 0.3))
    yaw_rate_sign = wrap(h.model_state()['yaw'] - b['yaw'])
    h.stop()
    h.spin_for(4.0, cmd=(0.0, -0.3))
    s_right = h.joints['steering_joint'][0]
    h.stop()
    ok = (fwd > 0 and v_wheel > 0 and abs(s_left - math.pi/2) < math.radians(2)
          and abs(s_right + math.pi/2) < math.radians(2) and yaw_rate_sign > 0)
    report('D1', ok, f'+v: robot moves {fwd:+.3f} m along +X, wheel {v_wheel:+.2f} rad/s; '
           f'+w pivot: steering {math.degrees(s_left):+.1f} deg, yaw change {math.degrees(yaw_rate_sign):+.1f} deg; '
           f'-w pivot: steering {math.degrees(s_right):+.1f} deg')


def straight(h, label, v, dist):
    h.stop()
    a, oa = h.model_state(), h.odom.pose.pose.position
    oa = (oa.x, oa.y)
    w0 = h.joints['drive_wheel_joint'][0]
    t_cmd = dist / abs(v)
    # the ramp adds v/(2a_acc) - v/(2a_dec) of time deficit; remove it from the command
    duration = t_cmd + abs(v) / (2*0.3) - abs(v) / (2*0.5)
    h.record = []
    h.spin_for(duration, cmd=(v, 0.0))
    h.stop(4.0)
    rec, h.record = h.record, None
    b = h.model_state()
    dx, dy = b['x'] - a['x'], b['y'] - a['y']
    along = dx*math.cos(a['yaw']) + dy*math.sin(a['yaw'])
    lat = -dx*math.sin(a['yaw']) + dy*math.cos(a['yaw'])
    wheel = (h.joints['drive_wheel_joint'][0] - w0) * R_DRIVE
    slip = (wheel - along) / wheel if abs(wheel) > 1e-6 else float('nan')
    od = h.odom.pose.pose.position
    odo = math.hypot(od.x - oa[0], od.y - oa[1])
    tilt = max(max(abs(h.model_state(poses=s)['roll']), abs(h.model_state(poses=s)['pitch'])) for _, s in rec)
    ok = abs(abs(along) - dist) / dist < 0.05 and abs(lat) < 0.05 and abs(slip) < 0.05
    report(label, ok, f'commanded {math.copysign(dist, v):+.2f} m at {v:+.2f} m/s: truth {along:+.3f} m, lateral '
           f'{lat*1000:+.0f} mm, yaw change {math.degrees(wrap(b["yaw"]-a["yaw"])):+.2f} deg; wheel travel '
           f'{wheel:+.3f} m (slip {slip*100:+.2f} %); odom {odo:.3f} m; max tilt {math.degrees(tilt):.3f} deg')


def d3(h):
    straight(h, 'D3 forward', 0.3, 2.0)


def d4(h):
    straight(h, 'D4 reverse', -0.3, 2.0)


def d5(h):
    for label, v, w in (('D5 left', 0.2, 0.1), ('D5 right', 0.2, -0.1)):
        h.stop()
        h.spin_for(5.0, cmd=(v, w))              # reach steady state
        h.record = []
        w0, s = h.joints['drive_wheel_joint'][0], h.model_state()
        h.spin_for(8.0, cmd=(v, w))
        rec, h.record = h.record, None
        steer = h.joints['steering_joint'][0]
        wheel = (h.joints['drive_wheel_joint'][0] - w0) * R_DRIVE
        pts = [h.model_state(poses=p) for _, p in rec]
        path = sum(math.hypot(q['x']-p['x'], q['y']-p['y']) for p, q in zip(pts, pts[1:]))
        dyaw = sum(wrap(q['yaw']-p['yaw']) for p, q in zip(pts, pts[1:]))
        radius = path / abs(dyaw)
        want = abs(v / w)
        slip = 1 - path / abs(wheel * math.cos(steer))
        report(label, abs(radius - want) / want < 0.10 and dyaw * w > 0,
               f'radius truth {radius:.3f} m (commanded {want:.2f}); steering {math.degrees(steer):+.1f} deg '
               f'(ideal {math.degrees(math.atan(w*WHEELBASE/v)):+.1f}); yaw rate {dyaw/8.0:+.4f} rad/s; '
               f'longitudinal slip {slip*100:+.2f} %')
    h.stop()


def d6(h):
    h.stop()
    h.spin_for(4.0, cmd=(0.0, 0.2))
    a = h.model_state()
    h.record = []
    h.spin_for(8.0, cmd=(0.0, 0.2))
    rec, h.record = h.record, None
    pts = [h.model_state(poses=p) for _, p in rec]
    move = max(math.hypot(p['x']-a['x'], p['y']-a['y']) for p in pts)
    dyaw = sum(wrap(q['yaw']-p['yaw']) for p, q in zip(pts, pts[1:]))
    h.stop()
    report('D6', move < 0.10 and dyaw > 0.5, f'pivot: base_footprint moved at most {move*1000:.0f} mm while '
           f'turning {math.degrees(dyaw):.0f} deg (yaw rate {dyaw/8:.3f} of 0.200 rad/s)')


def d7(h, label='D7', v=0.5):
    for direction in (1, -1):
        h.stop()
        h.record = []
        h.spin_for(4.0, cmd=(v*direction, 0.0))
        at_stop = h.now()
        h.stop(4.0)
        rec, h.record = h.record, None
        s = [(t, h.model_state(poses=p)) for t, p in rec]
        step = 20
        speeds = [(s[i][0], math.hypot(s[i+step][1]['x']-s[i][1]['x'], s[i+step][1]['y']-s[i][1]['y'])
                   / (s[i+step][0]-s[i][0])) for i in range(0, len(s)-step, step)]
        top = max(x for _, x in speeds)
        accel = max((b[1]-a[1])/(b[0]-a[0]) for a, b in zip(speeds, speeds[1:]))
        i0 = min(range(len(s)), key=lambda i: abs(s[i][0]-at_stop))
        dist = math.hypot(s[-1][1]['x']-s[i0][1]['x'], s[-1][1]['y']-s[i0][1]['y'])
        v0 = max(x for t, x in speeds if abs(t - at_stop) < 0.6)
        ideal = v0**2 / (2*0.5)
        pitch = max(abs(x['pitch']) for _, x in s)
        report(f'{label} {"forward" if direction > 0 else "reverse"}',
               accel <= 0.3*1.25 and abs(dist - ideal) <= max(0.2*ideal, 0.03),
               f'top speed {top:.3f} m/s; peak accel {accel:.3f} m/s2 (limit 0.3); stop from {v0:.3f} m/s in '
               f'{dist:.3f} m (v^2/2a = {ideal:.3f}); max pitch {math.degrees(pitch):.3f} deg')


def d9(h):
    h.stop()
    h.spin_for(4.0, cmd=(0.3, 0.0))
    last = h.now()
    h.drive(0.3, 0.0)
    start = h.joints['drive_wheel_joint'][1]
    h.spin_for(3.0, until=lambda: h.joints['drive_wheel_joint'][1] < start * 0.9)
    delay = h.now() - last
    h.spin_for(2.0)
    report('D9', delay <= 0.6 and abs(h.joints['drive_wheel_joint'][1]) < 0.05,
           f'wheel speed below 90 % {delay:.2f} s after the last command (timeout 0.5 s plus ramp); '
           f'final wheel speed {h.joints["drive_wheel_joint"][1]:.3f} rad/s')


def d10(h):
    """Square-like path: 4 x (1.5 m straight, 90 deg pivot). Odometry against truth."""
    h.stop()
    a, oa = h.model_state(), h.odom.pose.pose
    oq = oa.orientation
    o0 = (oa.position.x, oa.position.y, rpy((oq.w, oq.x, oq.y, oq.z))[2])
    for _ in range(4):
        h.spin_for(5.3, cmd=(0.3, 0.0))
        h.stop(3.0)
        h.spin_for(2.0, cmd=(0.0, 0.001))        # turn the wheel to 90 deg first
        goal = wrap(h.model_state()['yaw'] + math.pi/2)
        h.spin_for(20.0, cmd=(0.0, 0.25),
                   until=lambda: abs(wrap(h.model_state()['yaw'] - goal)) < 0.04)
        h.stop(3.0)
    b, ob = h.model_state(), h.odom.pose.pose
    q = ob.orientation

    def rel(x, y, yaw, x0, y0, yaw0):
        dx, dy = x-x0, y-y0
        return (dx*math.cos(yaw0)+dy*math.sin(yaw0), -dx*math.sin(yaw0)+dy*math.cos(yaw0), wrap(yaw-yaw0))

    t = rel(b['x'], b['y'], b['yaw'], a['x'], a['y'], a['yaw'])
    o = rel(ob.position.x, ob.position.y, rpy((q.w, q.x, q.y, q.z))[2], *o0)
    report('D10', None, f'odometry error after square: position {math.hypot(t[0]-o[0], t[1]-o[1])*1000:.0f} mm, '
           f'heading {math.degrees(wrap(t[2]-o[2])):+.1f} deg')


# --- lift, no load -------------------------------------------------------------
def fork_check(h):
    p = h.tine_point_world()[0]
    m = h.joints['mast_lift_joint'][0]
    c = h.joints['fork_carriage_joint'][0]
    truth = p[2]
    return m, c, truth, TINE_TOP_LOWERED + m + c


def f1(h):
    h.stop()
    h.spin_for(3.0)
    m, c, truth, from_joints = fork_check(h)
    report('F1', abs(m) < 0.002 and abs(truth - 0.045) < 0.003,
           f'mast {m*1000:.2f} mm, carriage {c*1000:.2f} mm, tine top {truth*1000:.1f} mm above floor')


def move_report(h, label, target, tol):
    code, peak = h.lift_to(target)
    m, c, truth, from_joints = fork_check(h)
    ok = code == 0 and abs(m - target) < tol and peak <= 0.05*1.1
    report(label, ok, f'goal {target:.3f}: result {code}; mast {m:.4f}, carriage {c:.4f} m; tine top truth '
           f'{truth:.4f} m, from joints {from_joints:.4f} (F7 diff {abs(truth-from_joints)*1000:.2f} mm); '
           f'peak mast speed {peak:.4f} m/s; effort mast {h.effort.get("mast_lift_joint", float("nan")):.0f}, '
           f'carriage {h.effort.get("fork_carriage_joint", float("nan")):.0f} N')


def f2(h):
    h.max_stage_gap = 0.0
    move_report(h, 'F2', 0.2, 0.005)


def f3(h):
    handle, _ = h.lift_goal(0.5)
    h.spin_for(5.0)
    cancel = handle.cancel_goal_async()
    rclpy.spin_until_future_complete(h, cancel, timeout_sec=10)
    h.spin_for(2.0)
    a = fork_check(h)
    h.spin_for(60.0)
    b = fork_check(h)
    drift = abs(b[2] - a[2])
    report('F3', 0.2 < a[0] < 0.5 and drift < 0.003,
           f'cancelled at mast {a[0]:.4f} m; tine height drift {drift*1000:.2f} mm in 60 s')


def f4(h):
    move_report(h, 'F4', 1.0, 0.005)
    truth = fork_check(h)[2]
    report('F4 height', abs(truth - 2.045) < 0.01, f'tine top truth {truth:.4f} m (expected 2.045)')
    s = h.model_state()
    report('F4 robot tilt', None, f'pitch {math.degrees(s["pitch"]):+.3f} deg, roll {math.degrees(s["roll"]):+.3f} deg')


def f5(h):
    move_report(h, 'F5', 0.0, 0.003)


def f6(h):
    for target in (-0.1, 1.2):
        if target > 0:
            h.lift_to(0.9)
        seen = []
        handle, t = h.lift_goal(target)
        accepted = bool(handle and handle.accepted)
        code = None
        if accepted:
            res = handle.get_result_async()

            def done():
                seen.append(h.joints['mast_lift_joint'][0])
                return res.done()

            h.spin_for(t + 20, until=done)
            code = res.result().result.error_code if res.done() else 'timeout'
        h.spin_for(3.0)
        m, c = h.joints['mast_lift_joint'][0], h.joints['fork_carriage_joint'][0]
        values = seen + [m]
        ok = min(values) > -0.003 and max(values) < 1.003 and c > -0.003 and c < 1.003
        report(f'F6 command {target}', ok, f'accepted {accepted}, result {code}; mast stayed in '
               f'[{min(values):.4f}, {max(values):.4f}]; end mast {m:.4f}, carriage {c:.4f}')
        h.lift_to(min(max(target, 0.0), 1.0))
    h.lift_to(0.0)


def f8(h, label='F8'):
    report(label, h.max_stage_gap < 0.005, f'largest |carriage - mast| seen: {h.max_stage_gap*1000:.2f} mm')


# --- stopping in a curve (recorded, no threshold) -----------------------------
def d11(h):
    h.stop()
    h.spin_for(6.0, cmd=(0.4, 0.2))
    a, at = h.model_state(), h.now()
    steer0 = h.joints['steering_joint'][0]
    h.record = []
    h.spin_for(4.0, cmd=(0.0, 0.0))
    rec, h.record = h.record, None
    steer_t = next((t - at for t, _ in rec if t - at >= 0.5), 0)
    b = h.model_state()
    dx, dy = b['x']-a['x'], b['y']-a['y']
    along = dx*math.cos(a['yaw']) + dy*math.sin(a['yaw'])
    left = -dx*math.sin(a['yaw']) + dy*math.cos(a['yaw'])
    arc_left = 2.0 * (1 - math.cos(along / 2.0))       # if the 2 m radius had been held
    report('D11 curved stop', None, f'from v 0.4 m/s, R 2.0 m: steering {math.degrees(steer0):+.1f} deg before, '
           f'{math.degrees(h.joints["steering_joint"][0]):+.1f} deg after the zero command; travelled {along:.3f} m, '
           f'{left*1000:+.0f} mm to the side (holding the arc would give {arc_left*1000:+.0f} mm); '
           f'heading change {math.degrees(wrap(b["yaw"]-a["yaw"])):+.1f} deg')


# --- pallet handling ------------------------------------------------------------
BRACKET_GAP = 0.0894      # load face to bracket front
SEATED_GAP = 0.090        # stop 0.6 mm short of bracket contact


def inverse(a):
    qi = (a[1][0], -a[1][1], -a[1][2], -a[1][3])
    return (tuple(-v for v in rotate(qi, a[0])), qi)


def pallet_on(h, name, frame='lolo', poses=None):
    """Pallet pose expressed in the robot model or fork carriage frame."""
    d = poses or h.poses
    base = d[h.m] if frame == 'lolo' else h.link_world(frame, d)
    return compose(inverse(base), d[name])


def gap(h, name, poses=None):
    """Distance from the fork load face to the pallet face nearest the robot."""
    pos, q = pallet_on(h, name, poses=poses)
    axis = rotate(q, (1.0, 0.0, 0.0))
    near_x = pos[0] + 0.6 * abs(axis[0])
    return -0.194 - near_x


def moved(h, name, start):
    return math.hypot(h.poses[name][0][0] - start[0][0], h.poses[name][0][1] - start[0][1])


def tilt_of(h, name, poses=None):
    r, p, _ = rpy((poses or h.poses)[name][1])
    return math.hypot(r, p)


def ramp_drive(h, v, w=0.0, accel=0.2, cruise=None, until=None, limit=60.0):
    """Drive with the test script limiting acceleration (used with raised forks)."""
    speed, start = 0.0, h.now()
    last = start
    while h.now() - start < limit:
        now = h.now()
        step = accel * (now - last)
        last = now
        speed = min(abs(v), speed + step)
        k = speed / abs(v)
        h.spin_for(0.03, cmd=(math.copysign(speed, v), w * k))
        if until and until():
            break
        if cruise is not None and now - start >= cruise:
            break
    while speed > 1e-3:
        speed = max(0.0, speed - accel * 0.05)
        k = speed / abs(v)
        h.spin_for(0.05, cmd=(math.copysign(speed, v), w * k))
    h.stop(1.5)


def place_pallet(h, model, name, side=0.0, far_is_plus_x=False):
    """Spawn on the floor in front of the forks, 0.2 m beyond the tips."""
    h.remove_model(name)
    robot = h.pose(h.m)
    local = ((-2.064, side, 0.001), (1, 0, 0, 0))
    pos = compose(((robot[0][0], robot[0][1], 0.0), robot[1]), local)[0]
    yaw = rpy(robot[1])[2] + (math.pi if far_is_plus_x else 0.0)
    h.spawn_model(model, name, pos[0], pos[1], 0.001, yaw)
    h.spin_for(2.0)
    return h.pose(name)


def insert(h, name, speed=0.1, stop_gap=SEATED_GAP):
    """Reverse into the pallet. Stops short of bracket contact, or when the pallet moves 30 mm."""
    start = h.pose(name)
    info = {'before_contact': 0.0}

    def done():
        g = gap(h, name)
        if g > 0.095:
            info['before_contact'] = max(info['before_contact'], moved(h, name, start))
        # start braking early enough: the ramp still travels speed^2 / (2 x 0.2)
        return g <= stop_gap + speed**2 / 0.4 + 0.008 or moved(h, name, start) > 0.030

    h.record = []
    ramp_drive(h, -speed, until=done, limit=40.0)
    rec, h.record = h.record, None
    # creep the last millimetres
    h.spin_for(6.0, cmd=(-0.02, 0.0), until=lambda: gap(h, name) <= stop_gap + 0.001)
    h.stop(2.0)
    zs = [d[name][0][2] for _, d in rec if name in d]
    info.update(gap=gap(h, name), moved=moved(h, name, start), z_max=max(zs) if zs else 0.0,
                tilt=max((tilt_of(h, name, d) for _, d in rec if name in d), default=0.0))
    return info


def withdraw(h, name, placed):
    start = h.model_state()
    ramp_drive(h, 0.1, until=lambda: gap(h, name) > 1.30, limit=40.0)
    return moved(h, name, placed)


def reset_forks(h):
    if h.joints['mast_lift_joint'][0] > 0.012:
        h.lift_to(0.01)


def h1(h):
    h.lift_to(0.01)
    place_pallet(h, 'pallet_dynamic_empty', 'p')
    i = insert(h, 'p')
    # push on gently to find where the bracket really touches
    start = h.pose('p')
    h.spin_for(5.0, cmd=(-0.02, 0.0), until=lambda: moved(h, 'p', start) > 0.003)
    contact = gap(h, 'p')
    h.stop(2.0)
    report('H1', i['moved'] < 0.010 and abs(contact - BRACKET_GAP) < 0.006,
           f'pallet moved {i["moved"]*1000:.2f} mm during the whole insertion; stop at gap '
           f'{i["gap"]*1000:.1f} mm; pushing on, pallet starts to move at gap {contact*1000:.1f} mm '
           f'(bracket geometry 89.4); F9: max pallet height {i["z_max"]*1000:.2f} mm, max tilt '
           f'{math.degrees(i["tilt"]):.3f} deg')
    ramp_drive(h, 0.1, until=lambda: gap(h, 'p') > 1.30, limit=40.0)
    h.remove_model('p')


def h2(h):
    h.lift_to(0.01)
    for side, expect_free in ((0.020, True), (-0.020, True), (0.030, False), (-0.030, False)):
        start = place_pallet(h, 'pallet_dynamic_empty', 'p', side=side)
        peak = [0.0]

        def done():
            peak[0] = max(peak[0], moved(h, 'p', start))
            return gap(h, 'p') <= 0.128 or peak[0] > 0.02      # 25 mm braking + margin

        ramp_drive(h, -0.1, until=done, limit=40.0)
        h.spin_for(6.0, cmd=(-0.02, 0.0), until=lambda: (peak.__setitem__(0, max(peak[0], moved(h, 'p', start))) or
                                                         gap(h, 'p') <= 0.092 or peak[0] > 0.02))
        h.stop(2.0)
        peak[0] = max(peak[0], moved(h, 'p', start))       # includes the braking distance
        touched = peak[0] > 0.003
        report(f'H2 offset {side*1000:+.0f} mm', touched != expect_free,
               f'expected {"free entry" if expect_free else "tine contact"}: pallet moved at most '
               f'{peak[0]*1000:.1f} mm; gap reached {gap(h, "p")*1000:.0f} mm')
        ramp_drive(h, 0.1, until=lambda: h.pose(h.m) is not None and gap(h, 'p') > 1.30, limit=40.0)
        h.remove_model('p')


def pick(h, model, far_is_plus_x=False, target=0.0525):
    reset_forks(h)
    h.lift_to(0.01)
    place_pallet(h, model, 'p', far_is_plus_x=far_is_plus_x)
    i = insert(h, 'p')
    h.max_stage_gap = 0.0
    code, _ = h.lift_to(target, settle=3.0)
    return i, code


def lift_state(h):
    return (f'mast {h.joints["mast_lift_joint"][0]:.4f}, carriage {h.joints["fork_carriage_joint"][0]:.4f} m; '
            f'effort mast {h.effort["mast_lift_joint"]:.0f}, carriage {h.effort["fork_carriage_joint"]:.0f} N')


def hold_check(h, label, mass, i, code, seconds=30.0):
    rel0 = pallet_on(h, 'p', 'fork_carriage_link')
    h.spin_for(seconds, cmd=(0.0, 0.0))
    rel1 = pallet_on(h, 'p', 'fork_carriage_link')
    slide = math.hypot(rel1[0][0]-rel0[0][0], rel1[0][1]-rel0[0][1])
    z, tilt = h.pose('p')[0][2], math.degrees(tilt_of(h, 'p'))
    want_m, want_c = (130 + mass) * 9.81, (70 + mass) * 9.81
    em, ec = h.effort['mast_lift_joint'], h.effort['fork_carriage_joint']
    ok = (code == 0 and i['moved'] < 0.010 and z > 0.040 and slide < 0.005 and tilt < 2.0
          and abs(em - want_m) < 0.2 * want_m and abs(ec - want_c) < 0.2 * want_c)
    report(label, ok, f'insert gap {i["gap"]*1000:.1f} mm (pallet moved {i["moved"]*1000:.2f} mm); lift result {code}; pallet bottom {z*1000:.1f} mm above '
           f'floor; tilt {tilt:.3f} deg; slide on forks in {seconds:.0f} s {slide*1000:.2f} mm; {lift_state(h)} '
           f'(static calculation {want_m:.0f} / {want_c:.0f} N); stage gap max {h.max_stage_gap*1000:.2f} mm')


def put_down(h, label):
    h.lift_to(0.01, settle=3.0)
    placed = h.pose('p')
    d = withdraw(h, 'p', placed)
    report(label, d < 0.010, f'pallet bottom {placed[0][2]*1000:.2f} mm after lowering; moved {d*1000:.2f} mm '
           f'during withdrawal; gap now {gap(h, "p"):.2f} m')
    h.remove_model('p')


def h3(h):
    i, code = pick(h, 'pallet_dynamic_empty')
    hold_check(h, 'H3 empty 20 kg', 20, i, code)
    put_down(h, 'H8 place and withdraw (20 kg)')


def carry(h, label):
    rel0 = pallet_on(h, 'p', 'fork_carriage_link')
    h.record = []
    for v, w, t in ((0.2, 0.0, 6.0), (-0.2, 0.0, 6.0), (0.2, 0.08, 6.0), (-0.2, -0.08, 6.0), (0.2, -0.08, 6.0),
                    (-0.2, 0.08, 6.0)):
        ramp_drive(h, v, w, cruise=t)
    rec, h.record = h.record, None
    slides, tilts, robot = [], [], []
    for _, d in rec[::10]:
        r = pallet_on(h, 'p', 'fork_carriage_link', d)
        slides.append(math.hypot(r[0][0]-rel0[0][0], r[0][1]-rel0[0][1]))
        tilts.append(tilt_of(h, 'p', d))
        robot.append(tilt_of(h, h.m, d))
    ok = max(slides) < 0.020 and math.degrees(max(tilts)) < 3.0 and math.degrees(max(robot)) < 0.5
    report(label, ok, f'straight and arcs at 0.2 m/s, 0.2 m/s2: max slide on forks {max(slides)*1000:.2f} mm; max '
           f'pallet tilt {math.degrees(max(tilts)):.3f} deg; max robot tilt {math.degrees(max(robot)):.3f} deg')


def h4(h):
    i, code = pick(h, 'pallet_dynamic_loaded')
    hold_check(h, 'H4 loaded 50 kg', 50, i, code)
    carry(h, 'H5 drive loaded')
    rel0 = pallet_on(h, 'p', 'fork_carriage_link')
    h.max_stage_gap = 0.0
    c1, _ = h.lift_to(0.8, settle=5.0)
    high = (h.pose('p')[0][2], math.degrees(tilt_of(h, 'p')), lift_state(h))
    c2, _ = h.lift_to(0.0525, settle=5.0)
    rel1 = pallet_on(h, 'p', 'fork_carriage_link')
    slide = math.hypot(rel1[0][0]-rel0[0][0], rel1[0][1]-rel0[0][1])
    ok = c1 == 0 and c2 == 0 and slide < 0.020 and high[1] < 3.0 and h.max_stage_gap < 0.005
    report('H6 loaded lift to 0.8', ok, f'results {c1}/{c2}; at top pallet bottom {high[0]:.4f} m, tilt {high[1]:.3f} deg, '
           f'{high[2]}; slide after return {slide*1000:.2f} mm; stage gap max {h.max_stage_gap*1000:.2f} mm; robot tilt '
           f'{math.degrees(tilt_of(h, h.m)):.3f} deg')
    put_down(h, 'H8 place and withdraw (50 kg)')


def h7(h):
    """Overload must be reported, must not reach the hard stop, and must not
    need a restart."""
    h.min_carriage = 0.0
    i, code = pick(h, 'pallet_dynamic_overload')
    h.spin_for(5.0)
    z = h.pose('p')[0][2]
    report('H7 overload 150 kg, goal 0.0525', code not in (0, 'rejected', 'timeout'),
           f'expected an aborted goal: controller result {code}; {lift_state(h)}; pallet bottom {z*1000:.1f} mm; '
           f'tilt {math.degrees(tilt_of(h, "p")):.2f} deg')
    code, _ = h.lift_to(0.2, settle=5.0)
    report('H7 overload, goal 0.2', code not in (0, 'rejected', 'timeout'),
           f'expected an aborted goal: controller result {code}; {lift_state(h)}; pallet bottom '
           f'{h.pose("p")[0][2]*1000:.1f} mm; tilt {math.degrees(tilt_of(h, "p")):.2f} deg')
    report('H7 carriage off its hard stop', h.min_carriage > CARRIAGE_STOP + 0.001,
           f'lowest carriage position {h.min_carriage*1000:.2f} mm (stop {CARRIAGE_STOP*1000:.0f} mm); '
           f'largest stage difference {h.max_stage_gap*1000:.1f} mm')
    down, _ = h.lift_to(0.01, settle=3.0)
    ramp_drive(h, 0.1, until=lambda: gap(h, 'p') > 1.30, limit=40.0)
    h.remove_model('p')
    # same simulation, no restart: both stages must still work
    h.max_stage_gap = 0.0
    up, _ = h.lift_to(0.2)
    m, c, truth, _ = fork_check(h)
    back, _ = h.lift_to(0.0)
    report('H7 recovery without restart', down == 0 and up == 0 and back == 0 and abs(c - 0.2) < 0.005
           and abs(truth - 0.445) < 0.006 and h.max_stage_gap < 0.005,
           f'lower {down}, raise {up}, return {back}; at goal 0.2: mast {m:.4f}, carriage {c:.4f} m, tine top '
           f'{truth:.4f} m (expected 0.445); stage gap max {h.max_stage_gap*1000:.2f} mm')


def h9(h):
    for model, offset, expect_tip in (('pallet_dynamic_offset_100', 60, False), ('pallet_dynamic_offset_150', 90, True)):
        # cargo is toward the pallet +X; far_is_plus_x puts it at the far end
        reset_forks(h)
        h.lift_to(0.01)
        place_pallet(h, model, 'p', far_is_plus_x=True)
        insert(h, 'p')
        code, _ = h.lift_to(0.0525, settle=2.0)
        h.spin_for(10.0, cmd=(0.0, 0.0))
        tilt = math.degrees(tilt_of(h, 'p'))
        tipped = tilt > 2.0
        com_world = compose(h.pose('p'), ((offset / 1000.0, 0, 0), (1, 0, 0, 0)))[0]
        com_robot = compose(inverse(h.pose(h.m)), (com_world, (1, 0, 0, 0)))[0]
        lifted = code == 0 and h.pose('p')[0][2] > 0.030      # otherwise the result means nothing
        report(f'H9 combined centre {offset} mm off', lifted and tipped == expect_tip,
               f'expected {"tip off" if expect_tip else "stay level"}: tilt {tilt:.2f} deg; centre is '
               f'{(-0.194 - com_robot[0])*1000:.0f} mm from the load face toward the tips; pallet bottom {h.pose("p")[0][2]*1000:.1f} mm; lift result {code}; {lift_state(h)}')
        h.lift_to(0.01, settle=3.0)
        ramp_drive(h, 0.1, until=lambda: gap(h, 'p') > 1.30, limit=40.0)
        h.remove_model('p')


def h10(h):
    """Needs the robot spawned at x=-7.4 y=2.064 yaw=1.5708 in lolo_physics_test."""
    h.spawn_model('pallet_dynamic_loaded', 'p', -7.4, 0.0, 1.401, math.pi / 2)
    h.spin_for(3.0)
    rest = h.pose('p')
    c0, _ = h.lift_to(0.71)
    i = insert(h, 'p', speed=0.08)
    h.max_stage_gap = 0.0
    c1, _ = h.lift_to(0.7525, settle=3.0)
    up = (h.pose('p')[0][2], math.degrees(tilt_of(h, 'p')))
    h.spin_for(15.0, cmd=(0.0, 0.0))
    c2, _ = h.lift_to(0.71, settle=3.0)
    placed = h.pose('p')
    d = withdraw(h, 'p', placed)
    ok = (c0 == 0 and c1 == 0 and c2 == 0 and i['moved'] < 0.010 and abs(i['gap'] - SEATED_GAP) < 0.004 and up[0] > 1.44 and up[1] < 2.0
          and abs(placed[0][2] - rest[0][2]) < 0.003 and d < 0.010
          and moved(h, 'p', rest) < 0.020)
    report('H10 rack level 1 (50 kg)', ok, f'pallet rests at {rest[0][2]:.4f} m; insert gap {i["gap"]*1000:.1f} mm, pallet '
           f'moved {i["moved"]*1000:.2f} mm; lifted to {up[0]:.4f} m, tilt {up[1]:.3f} deg; placed back at '
           f'{placed[0][2]:.4f} m; withdrawal moved it {d*1000:.2f} mm; total shift from start '
           f'{moved(h, "p", rest)*1000:.1f} mm; robot tilt {math.degrees(tilt_of(h, h.m)):.3f} deg')
    h.lift_to(0.0)


TESTS = {k: v for k, v in globals().items() if k[:1] in 'pdfh' and k[1:].isdigit()}


def main():
    args, rid = sys.argv[1:], ''
    if args and args[0] == '--robot-id':
        rid, args = args[1].strip('/'), args[2:]
    world, names = args[0], args[1:]
    rclpy.init()
    h = Harness(world, rid)
    try:
        h.wait_ready()
        for n in names:
            TESTS[n](h)
    finally:
        h.drive(0.0, 0.0)
        rclpy.shutdown()
        # The Gazebo Transport threads can crash during normal interpreter exit
        sys.stdout.flush()
        os._exit(0 if sys.exc_info()[0] is None else 1)


if __name__ == '__main__':
    main()
