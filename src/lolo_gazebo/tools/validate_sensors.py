#!/usr/bin/env python3
"""Step 06C sensor tests (docs/02_SENSORS.md Part 5).

Needs a running robot_sim.launch.py with sensors:=<profile> and the same
ROS_DOMAIN_ID and GZ_PARTITION. SIMULATION ONLY: it moves the robot and adds
and removes test objects.

  python3 validate_sensors.py [--robot-id lolo_01] <world_name> <profile> <test> [<test> ...]

--robot-id (Phase 5): the tests keep their single-robot topic names; every topic is mapped into the
robot namespace, frames get the '<robot_id>/' prefix and the Gazebo model is <robot_id>. Without it
nothing changes. Link-based pose lookups assume ONE robot in the world (see validate_physics.py).

<world_name> is the name inside the SDF file (lolo_warehouse_dev.sdf uses
"lolo_warehouse").

Run L1, L2, L4, L5, camera, depth, IMU and bumper tests in lolo_physics_test
with the robot at the origin; L3 in a warehouse world at the home pose.
"""
import math
import os
import sys
import tempfile
import time
import traceback
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

import validate_physics as vp
from validate_physics import compose, inverse, report, rotate, rpy

BASE_Z = 0.10635                       # base_link above base_footprint
SCAN_TOPICS = {'/scan': 'lidar_nav_frame', '/scan_front_left': 'lidar_front_left_frame',
               '/scan_front_right': 'lidar_front_right_frame'}
# Design values (02_SENSORS.md Part 1 §4.3): xyz in base_link, yaw
MOUNT = {'lidar_nav_frame': ((0.2386, 0.0, 1.760), 0.0),
         'lidar_front_left_frame': ((0.976, 0.327, 0.095), math.pi / 4),
         'lidar_front_right_frame': ((0.976, -0.327, 0.095), -math.pi / 4),
         'camera_fork_link': ((-0.1895, 0.0, 0.1725), math.pi),
         'imu_link': ((0.0, 0.0, 0.0), 0.0)}
SAMPLES = {'full': {'/scan': 1440, '/scan_front_left': 540, '/scan_front_right': 540},
           'light': {'/scan': 720, '/scan_front_left': 270, '/scan_front_right': 270}}
RATES = {'full': {'/scan': 10, '/scan_front_left': 10, '/scan_front_right': 10, '/imu/data': 100,
                  '/camera_fork/color/image_raw': 15, '/camera_fork/depth/image_raw': 15},
         'light': {'/scan': 10, '/scan_front_left': 5, '/scan_front_right': 5, '/imu/data': 100}}
BASIC = {**{t: LaserScan for t in SCAN_TOPICS}, '/imu/data': Imu}
CAMERA = {'/camera_fork/color/image_raw': Image, '/camera_fork/depth/image_raw': Image,
          '/camera_fork/color/camera_info': CameraInfo, '/camera_fork/depth/camera_info': CameraInfo,
          '/camera_fork/depth/points': PointCloud2}
# Directions (robot frame, deg) calculated as blocked, inside the 270 deg field (design §4.4)
BLOCKED = {'/scan': [], '/scan_front_left': [(-90, -70), (148, 180)],
           '/scan_front_right': [(-180, -148), (70, 90)]}
IMAGES = Path(__file__).resolve().parents[3] / 'docs' / 'images' / 'gazebo'


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def yaw_quat(yaw):
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def deg_dist(a, b):
    return abs((a - b + 180) % 360 - 180)


def intervals(values, step):
    """Merge sorted bearings (deg) into readable ranges."""
    out = []
    for v in sorted(values):
        if out and v - out[-1][1] <= step * 2.5:
            out[-1][1] = v
        else:
            out.append([v, v])
    return ', '.join(f'{a:.0f}..{b:.0f}' for a, b in out) or 'none'


def image_array(m):
    if m.encoding == '32FC1':
        return np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width)
    return np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)


def cloud_xyz(m):
    raw = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height * m.width, m.point_step)
    cols = [raw[:, f.offset:f.offset + 4].copy().view(np.float32)[:, 0] for f in m.fields[:3]]
    return np.stack(cols, 1).reshape(m.height, m.width, 3)


class Sensors(vp.Harness):
    def __init__(self, world, profile, rid=''):
        super().__init__(world, rid)
        self.profile = profile
        self.fp = self.fpre              # frame prefix: '' or '<robot_id>/'
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.tf_log = []
        for topic in ('/tf', '/tf_static'):
            qos = rclpy.qos.QoSProfile(depth=100, durability=(
                rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL if topic == '/tf_static'
                else rclpy.qos.DurabilityPolicy.VOLATILE))
            self.create_subscription(TFMessage, topic, lambda m, t=topic: self.tf_log.extend(
                (t, x.header.frame_id, x.child_frame_id) for x in m.transforms), qos)
        self.tmp = Path(tempfile.mkdtemp(prefix='lolo_targets_'))
        self.objects = []

    # --- multi-robot view (Phase 5): tests are written with single-robot names; with --robot-id
    # every topic is mapped into the robot namespace and graph queries strip it again.
    def _g(self, name):
        rid = getattr(self, 'rid', '')        # rclpy subscribes to /clock inside Node.__init__
        if not rid or name == '/clock' or name.startswith(f'/{rid}/'):
            return name
        return f'/{rid}{name}'

    def create_subscription(self, msg_type, topic, *a, **k):
        return super().create_subscription(msg_type, self._g(topic), *a, **k)

    def count_publishers(self, topic):
        return super().count_publishers(self._g(topic))

    def get_publishers_info_by_topic(self, topic, *a, **k):
        return super().get_publishers_info_by_topic(self._g(topic), *a, **k)

    def get_topic_names_and_types(self, *a, **k):
        out = super().get_topic_names_and_types(*a, **k)
        if not self.rid:
            return out
        pre = f'/{self.rid}/'
        return [(n[len(pre) - 1:], t) for n, t in out if n.startswith(pre)] + [(n, t) for n, t in out if n == '/clock']

    # --- messages ---
    def collect(self, specs, count=1, timeout=30.0):
        """New messages from several topics: {topic: [msg, ...]} (subscribes only now)."""
        got = {t: [] for t in specs}
        start = self.now()
        subs = [self.create_subscription(
            ty, t, lambda m, t=t: got[t].append(m) if stamp(m) > start + 0.15 else None,
            10 if ty is Contacts else qos_profile_sensor_data) for t, ty in specs.items()]
        self.spin_for(timeout, until=lambda: all(len(v) >= count for v in got.values()))
        for s in subs:
            self.destroy_subscription(s)
        return got

    def grab(self, topic, kind, count=1, timeout=30.0):
        msgs = self.collect({topic: kind}, count, timeout)[topic]
        assert len(msgs) >= count, f'{topic}: only {len(msgs)} of {count} messages'
        return msgs

    # --- test objects ---
    def place(self, name, size, pose, yaw=0.0, color=(0.6, 0.6, 0.6)):
        """Static box in the world. pose = world xyz of its centre."""
        c = ' '.join(str(v) for v in color) + ' 1'
        box = f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>'
        path = self.tmp / f'{name}.sdf'
        path.write_text(f'<sdf version="1.9"><model name="{name}"><static>true</static><link name="l">'
                        f'<visual name="v">{box}<material><ambient>{c}</ambient><diffuse>{c}</diffuse>'
                        f'</material></visual><collision name="c">{box}</collision></link></model></sdf>')
        req = (f'sdf_filename: "{path}", name: "{name}", pose: {{position: {{x: {pose[0]}, y: {pose[1]}, '
               f'z: {pose[2]}}}, orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}}}')
        out = self.gz_service(['-s', f'/world/{self.world}/create', '--reqtype', 'gz.msgs.EntityFactory',
                               '--reptype', 'gz.msgs.Boolean', '--req', req])
        assert 'true' in out, f'spawn failed: {out}'
        self.objects.append(name)
        self.spin_for(0.7)

    def clear(self):
        for name in self.objects:
            self.remove_model(name)
        self.objects = []
        self.spin_for(0.5)

    def mount_world(self, frame, local=((0.0, 0.0, 0.0), (1, 0, 0, 0))):
        """World pose of a pose given in a sensor mount (design values, lift 0)."""
        xyz, yaw = MOUNT[frame]
        mount = ((xyz[0], xyz[1], xyz[2] + BASE_Z), yaw_quat(yaw))
        return compose(compose(self.pose(self.m), mount), local)


# --- topics, types, frames ----------------------------------------------------
def expected_topics(h):
    return dict(BASIC, **(CAMERA if h.profile == 'full' else {})) if h.profile != 'off' else {}


def t1(h):
    h.spin_for(2.0)
    names = {n for n, _ in h.get_topic_names_and_types()}
    sensor = [n for n in names if n in dict(BASIC, **CAMERA) or n == '/safety/bumper_contact']
    want = set(expected_topics(h)) | ({'/safety/bumper_contact'} if h.profile != 'off' else set())
    advertised = {n for n in sensor if h.count_publishers(n)}
    got = h.collect(expected_topics(h), count=1, timeout=40.0) if want else {}
    silent = [t for t, m in got.items() if not m]
    report(f'T1 topics ({h.profile})', advertised == want and not silent,
           f'advertised sensor topics {len(advertised)} of expected {len(want)}; extra {sorted(advertised - want)}; '
           f'missing {sorted(want - advertised)}; no data {silent}')


def t2(h):
    specs = expected_topics(h)
    types = dict(h.get_topic_names_and_types())
    bad = [t for t, ty in specs.items() if types.get(t) != [f'sensor_msgs/msg/{ty.__name__}']]
    if types.get('/safety/bumper_contact') != ['ros_gz_interfaces/msg/Contacts']:
        bad.append('/safety/bumper_contact')
    got = h.collect(specs, count=12, timeout=60.0)
    notes, ok = [], not bad
    for t, want in RATES[h.profile].items():
        m = got[t]
        rate = (len(m) - 1) / (stamp(m[-1]) - stamp(m[0]))
        ok &= abs(rate - want) < 0.1 * want
        notes.append(f'{t} {rate:.1f} Hz (set {want})')
    for t, n in SAMPLES[h.profile].items():
        m = got[t][-1]
        ok &= len(m.ranges) == n
        notes.append(f'{t} {len(m.ranges)} rays, {math.degrees(m.angle_min):.2f}..{math.degrees(m.angle_max):.2f} deg, '
                     f'{m.range_min:.2f}..{m.range_max:.0f} m')
    if h.profile == 'full':
        c, d = got['/camera_fork/color/image_raw'][-1], got['/camera_fork/depth/image_raw'][-1]
        info = got['/camera_fork/color/camera_info'][-1]
        pc = got['/camera_fork/depth/points'][-1]
        ok &= (c.encoding, c.width, c.height, d.encoding) == ('rgb8', 640, 480, '32FC1')
        notes.append(f'colour {c.encoding} {c.width}x{c.height}; depth {d.encoding}; fx {info.k[0]:.2f}; '
                     f'cloud fields {[f.name for f in pc.fields]}, {pc.width}x{pc.height}')
    report(f'T2 types, rates per simulation second ({h.profile})', ok, f'wrong types {bad}; ' + '; '.join(notes))


def t3(h):
    got = h.collect(expected_topics(h), count=1, timeout=40.0)
    want = dict(SCAN_TOPICS, **{'/imu/data': 'imu_link'})
    if h.profile == 'full':
        want.update({t: 'camera_fork_optical_frame' for t in CAMERA})
        want['/camera_fork/depth/points'] = 'camera_fork_link'
    wrong, lookups = [], 0
    for t, frame in want.items():
        m = got[t][-1]
        if m.header.frame_id != h.fp + frame:
            wrong.append(f'{t}: {m.header.frame_id}')
        h.spin_for(0.3)
        lookups += h.tf.can_transform(h.fp + 'base_footprint', m.header.frame_id,
                                      rclpy.time.Time.from_msg(m.header.stamp))
    h.spin_for(2.0)
    parents = {}
    for topic, parent, child in h.tf_log:
        parents.setdefault(child, set()).add((topic, parent))
    double = {c: p for c, p in parents.items() if len(p) > 1}
    publishers = sorted({i.node_name for t in ('/tf', '/tf_static') for i in h.get_publishers_info_by_topic(t)})
    report('T3 frames and TF', not wrong and not double and lookups == len(want)
           and publishers in (['robot_state_publisher', 'tricycle_controller'],      # controller odometry TF
                              ['ekf_filter_node', 'robot_state_publisher']),         # ekf:=true (Step 09)
           f'{len(want)} topics checked, wrong frame {wrong}; TF lookup at message time {lookups}/{len(want)}; '
           f'frames with two parents or sources {double}; TF publishers {publishers}')


def t4(h):
    def lookup(parent, child):
        parent, child = h.fp + parent, h.fp + child
        h.spin_for(10.0, until=lambda: h.tf.can_transform(parent, child, rclpy.time.Time()))
        t = h.tf.lookup_transform(parent, child, rclpy.time.Time()).transform
        return ((t.translation.x, t.translation.y, t.translation.z),
                (t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z))

    def worst(dz_camera):
        errors = []
        for frame, (xyz, yaw) in MOUNT.items():
            p, q = lookup('base_link', frame)
            want = (xyz[0], xyz[1], xyz[2] + (dz_camera if frame == 'camera_fork_link' else 0.0))
            errors.append(max(math.dist(p, want), abs(vp.wrap(rpy(q)[2] - yaw))))
        return max(errors)

    h.lift_to(0.0)
    low = worst(0.0)
    # optical frame: Z out of the lens (camera X), X image right, Y image down
    _, q = lookup('camera_fork_link', 'camera_fork_optical_frame')
    axes = [tuple(round(v, 3) for v in rotate(q, a)) for a in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    optical = axes == [(0, -1, 0), (0, 0, -1), (1, 0, 0)]
    code, _ = h.lift_to(0.5)
    h.spin_for(1.0)
    high = worst(1.0)
    h.lift_to(0.0)
    report('T4 TF positions', low < 0.001 and high < 0.001 and optical and code == 0,
           f'largest error against design: lift 0 {low * 1000:.2f} mm (or rad x1000), at 0.5 m per stage with the '
           f'camera 1.000 m higher {high * 1000:.2f}; optical axes in camera frame {axes}')


# --- LiDAR ------------------------------------------------------------------------
def bearings(m, frame):
    yaw = math.degrees(MOUNT[frame][1])
    angle = np.degrees(m.angle_min + np.arange(len(m.ranges)) * m.angle_increment) + yaw
    return (angle + 180) % 360 - 180


def near_mask(m, limit):
    r = np.array(m.ranges)
    return np.isneginf(r) | (r < limit)


def l1(h):
    """Open floor, lift 0: near returns can only come from the robot itself."""
    h.lift_to(0.0)
    got = h.collect({t: LaserScan for t in SCAN_TOPICS}, count=5)
    for topic, frame in SCAN_TOPICS.items():
        m = got[topic][-1]
        b, near = bearings(m, frame), near_mask(m, 1.5)
        step = math.degrees(m.angle_increment)

        def inside(x, margin):
            return any(lo - margin <= x <= hi + margin or lo - margin <= x + 360 <= hi + margin
                       for lo, hi in BLOCKED[topic])

        outside = [x for x in b[near] if not inside(x, 3.0)]
        core = [i for i, x in enumerate(b) if any(lo + 3 <= x <= hi - 3 for lo, hi in BLOCKED[topic])]
        covered = float(np.mean(near[core])) if core else 1.0
        r = np.array(m.ranges)
        finite = r[near & np.isfinite(r)]
        report(f'L1 self-blocking {topic}', not outside and covered > 0.9,
               f'near returns (< 1.5 m or too close) at robot bearings {intervals(b[near], step)} deg; '
               f'{near.sum()} of {len(r)} rays ({near.mean() * 100:.1f} %); of them too close (-inf) '
               f'{np.isneginf(r).sum()}; distances {finite.min() if finite.size else 0:.2f}-'
               f'{finite.max() if finite.size else 0:.2f} m; outside calculated blocking +/-3 deg: {len(outside)}; '
               f'calculated sector covered {covered * 100:.0f} %')


def beam_values(msgs, angle):
    i = int(round((vp.wrap(angle) - msgs[0].angle_min) / msgs[0].angle_increment))
    i %= len(msgs[0].ranges) if msgs[0].angle_max - msgs[0].angle_min > 6.2 else 10**9
    return np.array([m.ranges[i] for m in msgs])


def target_ahead(h, frame, robot_bearing, distance, height, name='target'):
    """Box whose near face is `distance` from the sensor at a robot-frame bearing."""
    sensor = h.mount_world(frame)[0]
    heading = rpy(h.pose(h.m)[1])[2] + robot_bearing
    r = distance + 0.1
    h.place(name, (0.2, 0.2, height),
            (sensor[0] + r * math.cos(heading), sensor[1] + r * math.sin(heading), height / 2), heading)


def l2(h):
    h.lift_to(0.0)
    plan = {'/scan': ([0, 90, -90, 180], 2.4), '/scan_front_left': ([45, 0, 90], 0.6),
            '/scan_front_right': ([-45, 0, -90], 0.6)}
    for topic, (directions, height) in plan.items():
        frame = SCAN_TOPICS[topic]
        rows, errors = [], []
        for direction in directions:
            # the test world's rack stands about 8 m behind the robot
            for distance in (1.0, 3.0, 5.0 if direction == 180 else 8.0):
                target_ahead(h, frame, math.radians(direction), distance, height)
                msgs = h.grab(topic, LaserScan, count=10)
                values = beam_values(msgs, math.radians(direction) - MOUNT[frame][1])
                h.clear()
                mean = float(np.mean(values)) if np.isfinite(values).all() else float('inf')
                errors.append(abs(mean - distance))
                rows.append(f'{direction:+d}deg {distance:.0f}m->{mean:.3f}')
        report(f'L2 distance and bearing {topic}', max(errors) < 0.02,
               f'largest error {max(errors) * 1000:.1f} mm over {len(errors)} targets: ' + ', '.join(rows))


def l3(h):
    """Warehouse at the home pose: wall distances from the world geometry."""
    h.lift_to(0.0)
    m = h.grab('/scan', LaserScan, count=10)
    sensor = h.mount_world('lidar_nav_frame')[0]
    yaw = rpy(h.pose(h.m)[1])[2]
    rows, errors = [], []
    for world_deg in (180, -90, -135, -160, -110):      # toward the west and south walls (inner faces x=-12, y=-9)
        a = math.radians(world_deg)
        hits = []
        if math.cos(a) < -1e-6:
            hits.append((-12.0 - sensor[0]) / math.cos(a))
        if math.sin(a) < -1e-6:
            hits.append((-9.0 - sensor[1]) / math.sin(a))
        want = min(hits)
        values = beam_values(m, a - yaw)
        got = float(np.mean(values))
        errors.append(abs(got - want))
        rows.append(f'world {world_deg} deg: expected {want:.3f}, measured {got:.3f}')
    r = np.array(m[-1].ranges)
    report('L3 warehouse walls', max(errors) < 0.03,
           f'largest error {max(errors) * 1000:.1f} mm; ' + '; '.join(rows) +
           f'; rays with a return {np.isfinite(r).sum()} of {len(r)}')


def l4(h):
    calculated = {0.0: 0.0, 0.1: 0.0, 0.12: 0.0, 0.13: 27.9, 0.15: 10.6, 0.2: 12.9, 0.4: 15.6, 0.6: 18.3,
                  0.8: 25.4, 1.0: 15.7}
    rows, diffs = [], []
    for lift, want in calculated.items():
        h.lift_to(lift)
        m = h.grab('/scan', LaserScan, count=3)[-1]
        near = near_mask(m, 1.0)
        b = bearings(m, 'lidar_nav_frame')
        got = near.mean() * 100
        diffs.append(abs(got - want))
        rows.append(f'h {lift:.2f}: {got:.1f} % (calc {want:.1f}) at {intervals(b[near], 0.25)}')
    h.lift_to(0.0)
    report('L4 NAV while lifting', None, f'largest difference from the calculation {max(diffs):.1f} % points | '
           + ' | '.join(rows))


def l5(h):
    h.lift_to(0.0)
    for topic, direction, height in (('/scan', 0, 2.4), ('/scan_front_left', 45, 0.6)):
        frame = SCAN_TOPICS[topic]
        target_ahead(h, frame, math.radians(direction), 3.0, height)
        values = beam_values(h.grab(topic, LaserScan, count=150, timeout=60.0),
                             math.radians(direction) - MOUNT[frame][1])
        h.clear()
        std = float(np.std(values, ddof=1))
        report(f'L5 noise {topic}', abs(std - 0.01) < 0.002,
               f'{len(values)} scans of a flat face at 3 m: mean {values.mean():.4f} m, standard deviation '
               f'{std * 1000:.2f} mm (set 10.00)')


# --- camera -------------------------------------------------------------------------
def camera_point(h, x, y, z):
    """World position of a point in camera_fork_link (X forward, Y left, Z up)."""
    return h.mount_world('camera_fork_link', ((x, y, z), (1, 0, 0, 0)))


def c1(h):
    h.lift_to(0.0)
    targets = {'red': ((1.5, 0.40, 0.0), (1, 0, 0)), 'green': ((1.5, -0.40, 0.0), (0, 1, 0)),
               'blue': ((1.5, 0.0, 0.35), (0, 0, 1))}
    for name, (local, color) in targets.items():
        pose = camera_point(h, *local)
        h.place(name, (0.01, 0.15, 0.15), pose[0], rpy(pose[1])[2], color)
    img = image_array(h.grab('/camera_fork/color/image_raw', Image, count=3)[-1]).astype(int)
    info = h.grab('/camera_fork/color/camera_info', CameraInfo)[-1]
    h.clear()
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    found, errors = {}, []
    for index, (name, (local, _)) in enumerate(targets.items()):
        others = [i for i in range(3) if i != index]
        mask = ((img[..., index] > 60) & (img[..., index] > 2 * img[..., others[0]])
                & (img[..., index] > 2 * img[..., others[1]]))
        ys, xs = np.nonzero(mask)
        assert xs.size > 200, f'{name} target not seen'
        u, v = (xs.min() + xs.max() + 1) / 2, (ys.min() + ys.max() + 1) / 2     # outline centre
        depth = local[0] - 0.005
        want = (cx - fx * local[1] / depth, cy - fy * local[2] / depth)
        found[name] = (u, v)
        errors.append(math.hypot(u - want[0], v - want[1]))
    oriented = found['red'][0] < cx < found['green'][0] and found['blue'][1] < cy
    report('C1 image orientation', oriented, 'target centres (u, v): ' + ', '.join(
        f'{n} ({u:.0f}, {v:.0f})' for n, (u, v) in found.items()) + '; red left, green right, blue above expected')
    expected_fx = 320 / math.tan(math.radians(40))
    report('C2 camera info and projection', max(errors) < 3.0 and abs(fx - expected_fx) < 0.5 and abs(fy - fx) < 0.5,
           f'fx {fx:.2f}, fy {fy:.2f} (from 80 deg: {expected_fx:.2f}), cx {cx:.0f}, cy {cy:.0f}; projection error '
           f'{", ".join(f"{e:.2f}" for e in errors)} px')


def wall(h, distance):
    """Flat 1.5 x 1.0 m target whose front face is `distance` ahead of the camera."""
    pose = camera_point(h, distance + 0.01, 0.0, 0.25)
    h.place('wall', (0.02, 1.5, 1.0), pose[0], rpy(pose[1])[2])


def patch(a):
    return a[220:260, 300:340]


def d1(h):
    h.lift_to(0.0)
    rows, errors, noise = [], [], []
    for distance in (0.3, 1.0, 2.0, 4.0):
        wall(h, distance)
        frames = np.stack([patch(image_array(m)) for m in
                           h.grab('/camera_fork/depth/image_raw', Image, count=20, timeout=60.0)])
        h.clear()
        mean = float(np.mean(frames))
        std = float(np.median(np.std(frames, axis=0, ddof=1)))
        errors.append(abs(mean - distance))
        noise.append(std)
        rows.append(f'{distance:.1f} m -> {mean:.4f} (frame-to-frame std {std * 1000:.2f} mm)')
    report('D1 depth distance', max(errors) < 0.02, f'largest error {max(errors) * 1000:.1f} mm; ' + ', '.join(rows))
    report('D1 depth noise', None, f'median frame-to-frame std {np.median(noise) * 1000:.2f} mm: the single image '
           'noise setting (0.007) also acts on depth, so depth cannot be set separately')


def d2(h):
    h.lift_to(0.0)

    def values(distance):
        if distance is not None:
            wall(h, distance)
        a = image_array(h.grab('/camera_fork/depth/image_raw', Image, count=3)[-1])
        h.clear()
        p = patch(a)
        finite = p[np.isfinite(p)]
        text = (f'-inf {np.isneginf(p).mean() * 100:.0f} %, +inf {np.isposinf(p).mean() * 100:.0f} %, finite '
                f'{finite.size / p.size * 100:.0f} %' + (f' ({finite.min():.3f}..{finite.max():.3f} m)' if finite.size else ''))
        return p, text

    results = {d: values(d) for d in (0.06, 0.094, 6.0)}
    # 0.094 m is only 6 mm inside the limit, so depth noise (about 7 mm) lifts some
    # pixels over 0.10 m. Required there: nothing from behind the surface
    seated = results[0.094][0]
    behind = seated[np.isfinite(seated) & (seated > 0.094 + 0.04)]
    ok = (np.isneginf(results[0.06][0]).all() and behind.size == 0 and not np.isposinf(seated).any()
          and np.isposinf(results[6.0][0]).all())
    report('D2 outside the depth range', ok, 'flat target in the image centre: ' + '; '.join(
        f'at {d} m: {t}' for d, (_, t) in results.items()) + f' (0.094 m = face of a seated load); pixels from behind it: {behind.size}')


def d3(h):
    h.lift_to(0.0)
    wall(h, 2.0)
    got = h.collect({'/camera_fork/depth/points': PointCloud2, '/camera_fork/depth/points_raw': PointCloud2,
                     '/camera_fork/depth/image_raw': Image}, count=3, timeout=60.0)
    robot = h.pose(h.m)
    h.clear()
    want_x = MOUNT['camera_fork_link'][0][0] - 2.0
    results = {}
    for topic in ('/camera_fork/depth/points', '/camera_fork/depth/points_raw'):
        m = got[topic][-1]
        points = cloud_xyz(m)[220:260, 300:340].reshape(-1, 3)
        points = points[np.isfinite(points).all(1)]
        h.spin_for(0.3)
        t = h.tf.lookup_transform(h.fp + 'base_footprint', m.header.frame_id, rclpy.time.Time()).transform
        pose = ((t.translation.x, t.translation.y, t.translation.z),
                (t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z))
        centre = compose(pose, (tuple(points.mean(0)), (1, 0, 0, 0)))[0]
        results[topic] = (m.header.frame_id, centre)
    frame, c = results['/camera_fork/depth/points']
    raw_frame, rc = results['/camera_fork/depth/points_raw']
    ok = frame == h.fp + 'camera_fork_link' and abs(c[0] - want_x) < 0.02 and abs(c[1]) < 0.03
    report('D3 point cloud frame', ok,
           f'wall face expected at x {want_x:.3f} m in base_footprint. Relayed cloud ({frame}) centre '
           f'({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}); raw cloud ({raw_frame}) would appear at '
           f'({rc[0]:.3f}, {rc[1]:.3f}, {rc[2]:.3f})')


def d4(h):
    from PIL import Image as Picture
    from PIL import ImageDraw
    rows = []

    def shot(label):
        got = h.collect({'/camera_fork/color/image_raw': Image, '/camera_fork/depth/image_raw': Image}, count=3)
        colour = image_array(got['/camera_fork/color/image_raw'][-1])
        depth = image_array(got['/camera_fork/depth/image_raw'][-1])
        grey = np.where(np.isfinite(depth), 255 - np.clip(depth / 5.0, 0, 1) * 215, 0).astype(np.uint8)
        shown = np.stack([grey] * 3, -1)
        shown[np.isneginf(depth)] = (200, 40, 40)
        pair = Picture.new('RGB', (1290, 506), 'white')
        pair.paste(Picture.fromarray(colour), (0, 26))
        pair.paste(Picture.fromarray(shown), (650, 26))
        ImageDraw.Draw(pair).text((8, 8), label + '   |   right: depth, near = light, black = beyond 5 m, '
                                  'red = closer than 0.10 m', fill='black')
        rows.append(pair)

    h.lift_to(0.01)
    vp.place_pallet(h, 'pallet_dynamic_loaded', 'p')
    shot('approach, forks 0.065 m')
    vp.insert(h, 'p')
    shot('seated, forks 0.065 m')
    h.lift_to(0.0525)
    shot('lifted 50 mm clear')
    h.lift_to(0.01)
    vp.ramp_drive(h, 0.1, until=lambda: vp.gap(h, 'p') > 1.30, limit=40.0)
    h.remove_model('p')
    h.lift_to(0.0)
    sheet = Picture.new('RGB', (1290, 506 * len(rows) + 8 * (len(rows) - 1)), (120, 120, 120))
    for i, row in enumerate(rows):
        sheet.paste(row, (0, i * 514))
    IMAGES.mkdir(parents=True, exist_ok=True)
    sheet.resize((968, sheet.height * 968 // 1290)).save(IMAGES / 'sensor_camera_pallet.png')
    report('D4 pallet view', None, 'saved docs/images/gazebo/sensor_camera_pallet.png')


# --- IMU ---------------------------------------------------------------------------
def imu_arrays(msgs):
    acc = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for m in msgs])
    gyro = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in msgs])
    return acc, gyro


def i1(h):
    h.stop(5.0)
    msgs = h.grab('/imu/data', Imu, count=6000, timeout=70.0)
    acc, gyro = imu_arrays(msgs)
    am, asd, gm, gsd = acc.mean(0), acc.std(0), gyro.mean(0), gyro.std(0)
    ok = (abs(am[2] - 9.8) < 0.1 and np.abs(am[:2]).max() < 0.03 and np.abs(gm).max() < 0.001
          and 0.015 < asd.mean() < 0.025 and 0.0015 < gsd.mean() < 0.0025)
    q = msgs[-1].orientation
    report('I1 IMU at rest', ok, f'{len(msgs)} samples: accel mean {np.round(am, 4).tolist()}, std '
           f'{np.round(asd, 4).tolist()} (set 0.02); gyro mean {np.round(gm, 5).tolist()}, std '
           f'{np.round(gsd, 5).tolist()} (set 0.002); orientation w {q.w:.4f} z {q.z:.4f}; '
           f'orientation covariance[0] {msgs[-1].orientation_covariance[0]}')


def i2(h):
    def window(cmd, settle, seconds):
        got = []
        h.spin_for(settle, cmd=cmd)
        sub = h.create_subscription(Imu, '/imu/data', got.append, qos_profile_sensor_data)
        h.record = []
        h.spin_for(seconds, cmd=cmd)
        rec, h.record = h.record, None
        h.destroy_subscription(sub)
        return imu_arrays(got), rec

    def truth(rec):
        t = np.array([r[0] for r in rec])
        states = [h.model_state(poses=s) for _, s in rec]
        yaw = np.unwrap([s['yaw'] for s in states])
        x, y = np.array([s['x'] for s in states]), np.array([s['y'] for s in states])
        forward = (np.diff(x) * np.cos(yaw[:-1]) + np.diff(y) * np.sin(yaw[:-1])) / np.diff(t)
        return np.polyfit(t, yaw, 1)[0], np.polyfit((t[1:] + t[:-1]) / 2, forward, 1)[0], float(np.mean(forward))

    h.stop(3.0)
    (acc, _), rec = window((0.5, 0.0), 0.3, 1.0)       # speeding up from rest at the 0.3 m/s2 limit
    _, accel_truth, _ = truth(rec)
    h.stop(3.0)
    report('I2 straight acceleration', acc[:, 0].mean() > 0.15 and abs(acc[:, 0].mean() - accel_truth) < 0.08,
           f'IMU x mean {acc[:, 0].mean():+.3f} m/s2, from ground truth {accel_truth:+.3f}; y '
           f'{acc[:, 1].mean():+.3f}')
    def headings():
        q = h.grab('/imu/data', Imu)[-1].orientation
        return rpy((q.w, q.x, q.y, q.z))[2], h.model_state()['yaw']

    imu0, yaw0 = headings()
    for label, w in (('left', 0.25), ('right', -0.25)):
        (acc, gyro), rec = window((0.3, w), 6.0, 5.0)
        yaw_rate, _, speed = truth(rec)
        h.stop(3.0)
        error = abs(gyro[:, 2].mean() - yaw_rate) / abs(yaw_rate)
        centripetal = speed * yaw_rate
        report(f'I2 turn {label}', error < 0.05 and np.sign(gyro[:, 2].mean()) == np.sign(w)
               and np.sign(acc[:, 1].mean()) == np.sign(w) and abs(acc[:, 1].mean() - centripetal) < 0.03,
               f'gyro z {gyro[:, 2].mean():+.4f} rad/s, ground truth {yaw_rate:+.4f} (error {error * 100:.1f} %); '
               f'accel y {acc[:, 1].mean():+.4f} m/s2, speed x yaw rate {centripetal:+.4f}')
        imu1, yaw1 = headings()
        turned, true_turned = vp.wrap(imu1 - imu0), vp.wrap(yaw1 - yaw0)
        report(f'I2 orientation after turn {label}', abs(vp.wrap(turned - true_turned)) < math.radians(1.0),
               f'heading change since the first reading: IMU {math.degrees(turned):+.2f} deg, ground truth '
               f'{math.degrees(true_turned):+.2f} deg')


# --- bumper --------------------------------------------------------------------------
def b1(h):
    h.lift_to(0.0)
    contacts = []
    sub = h.create_subscription(Contacts, '/safety/bumper_contact', contacts.append, 50)
    h.stop(5.0)
    standing = sum(len(m.contacts) for m in contacts)
    report('B1 bumper while standing', standing == 0, f'{standing} contacts in 5 s')
    for side in (1, -1):
        start = h.pose(h.m)
        post = compose((start[0], start[1]), ((1.45, side * 0.30, 0.0), (1, 0, 0, 0)))[0]
        h.place('post', (0.06, 0.06, 0.112), (post[0], post[1], 0.056), rpy(start[1])[2], (0.9, 0.6, 0.1))
        contacts.clear()
        h.spin_for(12.0, cmd=(0.1, 0.0), until=lambda: any(m.contacts for m in contacts))
        robot = h.pose(h.m)
        h.stop(1.0)
        found = [c for m in contacts for c in m.contacts]
        names = sorted({n for c in found for n in (c.collision1.name, c.collision2.name) if 'lolo' in n})
        local = [compose(inverse(robot), ((p.x, p.y, p.z), (1, 0, 0, 0)))[0] for c in found for p in c.positions]
        bumper = bool(names) and all('safety_bumper_link' in n or 'bumper_segment' in n for n in names)
        y = float(np.mean([p[1] for p in local])) if local else 0.0
        x = float(np.mean([p[0] for p in local])) if local else 0.0
        report(f'B1 bumper hits a post on the {"left" if side > 0 else "right"}', bumper and np.sign(y) == side,
               f'{len(found)} contact entries; robot collision names {names}; contact point in the robot frame '
               f'x {x:.3f}, y {y:+.3f} m')
        h.spin_for(4.0, cmd=(-0.1, 0.0))
        h.stop(1.5)
        h.clear()
    h.destroy_subscription(sub)


# --- clock ---------------------------------------------------------------------------
def k1(h):
    def control(pause):
        return h.gz_service(['-s', f'/world/{h.world}/control', '--reqtype', 'gz.msgs.WorldControl',
                             '--reptype', 'gz.msgs.Boolean', '--req', f'pause: {"true" if pause else "false"}'])

    def wall_spin(seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(h, timeout_sec=0.02)

    got, ages = [], []
    sub = h.create_subscription(LaserScan, '/scan', lambda m: (got.append(m), ages.append(h.now() - stamp(m))),
                                qos_profile_sensor_data)
    h.spin_for(5.0)
    publishers = len(h.get_publishers_info_by_topic('/clock'))
    control(True)
    wall_spin(2.0)
    before, t0 = len(got), h.now()
    wall_spin(4.0)
    during, advanced = len(got) - before, h.now() - t0
    control(False)
    wall_spin(3.0)
    after = len(got) - before - during
    h.destroy_subscription(sub)
    stamps = np.array([stamp(m) for m in got])
    monotonic = bool((np.diff(stamps) > 0).all())
    report('K1 simulation clock', publishers == 1 and during == 0 and advanced < 0.001 and after > 5 and monotonic
           and max(abs(a) for a in ages) < 0.5,
           f'/clock publishers {publishers}; paused 4 s: {during} scans, clock advanced {advanced:.3f} s; after '
           f'resume {after} scans; stamps increasing {monotonic}; scan age at arrival median '
           f'{np.median(ages) * 1000:.0f} ms, max {max(ages) * 1000:.0f} ms (simulation time)')


TESTS = {k: globals()[k] for k in ('t1', 't2', 't3', 't4', 'l1', 'l2', 'l3', 'l4', 'l5', 'c1', 'd1', 'd2', 'd3', 'd4',
                                   'i1', 'i2', 'b1', 'k1')}


def main():
    args, rid = sys.argv[1:], ''
    if args and args[0] == '--robot-id':
        rid, args = args[1].strip('/'), args[2:]
    world, profile, names = args[0], args[1], args[2:]
    rclpy.init()
    h = Sensors(world, profile, rid)
    failed = False
    try:
        h.wait_ready()
        for n in names:
            try:
                TESTS[n](h)
            except Exception as error:          # keep going: report and clean up
                failed = True
                report(n.upper(), False, f'test did not run: {type(error).__name__}: {error}')
                h.clear()
    except BaseException:                   # os._exit below would hide the traceback
        failed = True
        traceback.print_exc()
    finally:
        h.drive(0.0, 0.0)
        rclpy.shutdown()
        sys.stdout.flush()
        os._exit(1 if failed else 0)


if __name__ == '__main__':
    main()
