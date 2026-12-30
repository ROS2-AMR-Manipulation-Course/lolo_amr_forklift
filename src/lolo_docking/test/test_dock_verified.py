"""Alignment maths and decision of scripts/dock_verified.py, with known robot poses."""
import importlib.util
import math
import os

import pytest
import yaml

ROOT = os.path.join(os.path.dirname(__file__), '..')
spec = importlib.util.spec_from_file_location('dock_verified', os.path.join(ROOT, 'scripts', 'dock_verified.py'))
dv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dv)


def quat_z(angle):
    return (0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))


def reading(angle_deg, side):
    """Marker pose as seen by a robot with the given heading error and side offset.

    A "camera" at the base origin with no rotation keeps the expected values readable.
    World: pallet face centre at the origin, pallet axis +X; aligned robot faces -X at x = -1.46.
    """
    heading = math.pi + math.radians(angle_deg)
    dx, dy = 1.46, -side
    position = (math.cos(heading) * dx + math.sin(heading) * dy,
                -math.sin(heading) * dx + math.cos(heading) * dy, 0.279)
    # marker in the world: X to -Y, Y up, Z out of the face (-X)
    marker_world = (0.5, -0.5, -0.5, 0.5)
    orientation = dv.quat_multiply(quat_z(-heading), marker_world)
    return dv.alignment((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), position, orientation)


@pytest.mark.parametrize('angle_deg', [0.0, 2.0, -2.0])
@pytest.mark.parametrize('side', [0.0, 0.1, -0.05])
def test_alignment(angle_deg, side):
    angle, offset = reading(angle_deg, side)
    assert math.degrees(angle) == pytest.approx(angle_deg, abs=1e-2)
    assert offset == pytest.approx(side, abs=1e-4)


def tine_offset(angle_deg, side, depth):
    """Independent geometry: where the rear axis of the robot crosses a depth into the pallet (world y)."""
    heading = math.pi + math.radians(angle_deg)          # robot faces away from the pallet
    start = (-1.46, side)
    back = (-math.cos(heading), -math.sin(heading))      # direction of the forks
    travel = (depth - start[0]) / back[0]
    return start[1] + travel * back[1]


@pytest.mark.parametrize('angle_deg, side', [(0.8, 0.03), (-0.8, 0.03), (1.0, 0.0), (-1.4, -0.02)])
def test_predicted_offset(angle_deg, side):
    expected = max((tine_offset(angle_deg, side, z) for z in (0.0, 0.6725)), key=abs)
    assert dv.predicted_offset(math.radians(angle_deg), side) == pytest.approx(expected, abs=2e-4)


def test_judge():
    assert dv.judge([reading(0.0, 0.04)] * 3)[0]
    assert not dv.judge([reading(0.0, 0.05)] * 3)[0]
    assert dv.judge([reading(1.0, 0.0)] * 3)[0]            # 37 mm at depth
    assert not dv.judge([reading(1.4, 0.0)] * 3)[0]        # 52 mm
    assert not dv.judge([reading(0.8, 0.03)] * 3)[0]       # same sign adds up: D3a touched here
    assert dv.judge([reading(-0.8, 0.03)] * 3)[0]          # opposite signs cancel: D3a went in
    assert not dv.judge([reading(2.5, -0.07)] * 3)[0]      # inside the offset limit, angle guard
    assert dv.judge([reading(0.1, 0.0), reading(0.1, 0.0), reading(5.0, 0.2)])[0]  # median


def test_rotation_matches_docking_config():
    with open(os.path.join(ROOT, 'config', 'docking_server.yaml')) as f:
        dock = yaml.safe_load(f)['/**/docking_server']['ros__parameters']['pallet_dock']
    assert dock['external_detection_rotation_pitch'] == dv.ROTATION_PITCH
    assert dock['external_detection_rotation_roll'] == 0.0
    assert dock['external_detection_rotation_yaw'] == 0.0
    assert dock['external_detection_translation_x'] == -dv.DOCK_DISTANCE
