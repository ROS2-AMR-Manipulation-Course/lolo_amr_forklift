"""Replicates the dock pose maths of SimpleNonChargingDock (Nav2 1.3.13) with the LOLO marker convention.

Robot at the origin, forks towards -X, marker 2.2 m behind base_footprint and facing the robot.
"""
import math
import os

import numpy as np
import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'docking_server.yaml')


def quat_to_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def set_euler(about_y, about_x, about_z):
    """tf2::Quaternion::setEuler(yaw about Y, pitch about X, roll about Z)."""
    cy, sy = math.cos(about_y / 2), math.sin(about_y / 2)
    cp, sp = math.cos(about_x / 2), math.sin(about_x / 2)
    cr, sr = math.cos(about_z / 2), math.sin(about_z / 2)
    return (cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            sr * cp * cy - cr * sp * sy, cr * cp * cy + sr * sp * sy)


def test_dock_pose():
    with open(CONFIG) as f:
        p = yaml.safe_load(f)['/**/docking_server']['ros__parameters']['pallet_dock']
    # marker axes in the robot frame: X right = +y, Y up = +z, Z out of the face = +x (towards the robot)
    marker = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float)
    extra = set_euler(p['external_detection_rotation_pitch'], p['external_detection_rotation_roll'],
                      p['external_detection_rotation_yaw'])
    rotation = marker @ quat_to_matrix(*extra)
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    tx, ty = p['external_detection_translation_x'], p['external_detection_translation_y']
    x = -2.2 + math.cos(yaw) * tx - math.sin(yaw) * ty
    y = math.sin(yaw) * tx + math.cos(yaw) * ty
    assert abs(abs(yaw) - math.pi) < 1e-3          # dock X axis points into the pallet
    assert abs(x - (-0.74)) < 0.01 and abs(y) < 0.01   # stop point: 1.46 m in front of the marker
