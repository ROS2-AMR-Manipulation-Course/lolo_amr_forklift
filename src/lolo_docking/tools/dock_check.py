#!/usr/bin/env python3
"""Simulation test helper for docking at pallet 8 (dock_out_DO1), using Gazebo's true poses.

  dock_check.py                          report the error of where the robot is now
  dock_check.py --start 0.0 0.0          place the robot at the start pose (side offset m, angle deg)
  dock_check.py --start 0.10 5           start 0.10 m to the side and turned 5 degrees

Errors are against the D2 stop point: base_footprint 1.46 m in front of the pallet face, forks towards it.
"tip side error" is how far the fork tips would miss sideways at the pallet face.
Gazebo only. GZ_PARTITION defaults to lolo. --start teleports the model.
Not installed: run it from the source tree, python3 src/lolo_docking/tools/dock_check.py ...
"""
import argparse
import math
import os
import re
import subprocess

STOP_DISTANCE = 1.46      # m, same as -external_detection_translation_x
FACE_FROM_CENTRE = 0.6    # m, pallet half length
FORK_TIP = 1.264          # m behind base_footprint
START_X, START_Y = 6.7, -1.0


def gz(*args):
    env = dict(os.environ, GZ_PARTITION=os.environ.get('GZ_PARTITION', 'lolo'))
    return subprocess.run(['gz', *args], env=env, capture_output=True, text=True, timeout=15).stdout


def pose(model):
    """(x, y, yaw) of a model from `gz model -p`."""
    out = gz('model', '-m', model, '-p')
    number = r'(-?\d+(?:\.\d+)?(?:e-?\d+)?)'
    triples = re.findall(rf'\[\s*{number}[\s|,]+{number}[\s|,]+{number}\s*\]', out)
    if len(triples) < 2:
        raise SystemExit(f'could not read the pose of {model} from gz:\n{out}')
    return float(triples[0][0]), float(triples[0][1]), float(triples[1][2])


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--start', nargs=2, type=float, metavar=('SIDE_M', 'ANGLE_DEG'))
    args = parser.parse_args()
    if args.start:
        side, yaw = args.start[0], math.pi + math.radians(args.start[1])
        request = (f'name: "lolo", position: {{x: {START_X}, y: {START_Y + side}, z: 0.0}}, '
                   f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        print(gz('service', '-s', '/world/lolo_warehouse/set_pose', '--reqtype', 'gz.msgs.Pose',
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', request).strip())
        return
    px, py, pyaw = pose('dock_out_DO1')
    rx, ry, ryaw = pose('lolo')
    # Pallet-face frame: u into the pallet, v to the left of u; origin at the west face centre.
    c, s = math.cos(pyaw), math.sin(pyaw)
    dx, dy = rx - (px - c * FACE_FROM_CENTRE), ry - (py - s * FACE_FROM_CENTRE)
    u, v = c * dx + s * dy, -s * dx + c * dy
    angle = wrap(ryaw - pyaw - math.pi)          # 0 when the forks point straight into the pallet
    tip = v + math.sin(angle) * FORK_TIP
    print(f'distance error  {(u + STOP_DISTANCE) * 1000:+7.1f} mm   (+ = too close to the pallet)')
    print(f'side error      {v * 1000:+7.1f} mm')
    print(f'angle error     {math.degrees(angle):+7.2f} deg')
    print(f'tip side error  {tip * 1000:+7.1f} mm')
    print('PASS' if abs(v) < 0.015 and abs(angle) < math.radians(0.5) else 'FAIL',
          '(limits: side 15 mm, angle 0.5 deg)')


if __name__ == '__main__':
    main()
