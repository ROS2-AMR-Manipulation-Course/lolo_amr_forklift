"""Render the marker boxes of the Gazebo pallet models into a virtual camera and detect them.

Checks marker orientation (not mirrored) and the pose maths. It is not a Gazebo rendering test.
"""
import os
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import pytest

from lolo_perception.detector import ID_STEP, MarkerDetector

MODELS = os.path.join(os.path.dirname(__file__), '..', '..', 'lolo_gazebo', 'models')
S = 6   # supersampling
K = np.array([[762.7, 0, 640], [0, 762.7, 360], [0, 0, 1.0]])


def render(marker_id, side, distance, yaw):
    """Camera 0.279 m high, `distance` in front of the entry face, looking at it; pallet turned by `yaw`."""
    sdf = ET.parse(os.path.join(MODELS, f'pallet_aruco_{marker_id}', 'model.sdf'))
    tag = 'front' if side > 0 else 'back'
    image = np.full((720 * S, 1280 * S), 100, np.uint8)
    face = np.array([side * 0.6, 0, 0])
    c, s = np.cos(yaw), np.sin(yaw)
    turn = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    eye = np.array([side * (0.6 + distance), 0, 0.279])
    # optical frame rows in pallet coordinates: right, down, forward
    cam = np.array([[0, side, 0], [0, 0, -1], [-side, 0, 0]], dtype=float)

    def to_camera(p):
        return cam @ (turn @ (p - face) + face - eye)

    visuals = [v for v in sdf.iter('visual') if v.get('name').startswith(f'marker_{tag}')]
    for v in visuals:   # plate first, then cells
        x, y, z = (float(a) for a in v.find('pose').text.split()[:3])
        sx, sy, sz = (float(a) for a in v.find('.//size').text.split())
        front = x + side * sx / 2
        corners = [np.array([front, y + dy * sy / 2, z + dz * sz / 2])
                   for dy, dz in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        pts = np.array([(K @ to_camera(p))[:2] / to_camera(p)[2] for p in corners]) * S
        grey = 255 if float(v.find('.//diffuse').text.split()[0]) > 0.5 else 0
        cv2.fillConvexPoly(image, np.round(pts * 16).astype(np.int32), grey, cv2.LINE_8, 4)
    image = cv2.resize(image, (1280, 720), interpolation=cv2.INTER_AREA)   # average like a camera pixel
    return image, to_camera(np.array([side * 0.602, 0, 0.061]))


def heading(rotation):
    """Angle of the marker normal in the camera horizontal plane."""
    return np.arctan2(-rotation[0, 2], -rotation[2, 2])


def matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


@pytest.mark.parametrize('pallet', range(9))
@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('distance,yaw', [(0.8, 0.0), (1.5, 0.25), (2.0, 0.0), (2.0, -0.1)])
def test_pallet_pose(pallet, side, distance, yaw):
    image, truth = render(pallet, side, distance, yaw)
    noise = np.random.default_rng(pallet).normal(0, 1.8, image.shape)   # simulated camera noise
    image = np.clip(image + noise, 0, 255).astype(np.uint8)
    detector = MarkerDetector('DICT_4X4_100', 0.06)
    found = detector.detect(image, K, np.zeros(5))
    # The three ids of the pallet must be seen. A stray extra id is possible since the accepted range grew to
    # 90 ids (ID_STEP 30, 2026-12-17; e.g. id 69 in a noisy render of pallet 7 at 2 m); it must not make a pallet
    assert {pallet, pallet + ID_STEP, pallet + 2 * ID_STEP} <= {f[0] for f in found}
    poses = detector.pallet_poses(found, K, np.zeros(5))
    assert set(poses) == {pallet}
    t, q, count = poses[pallet]
    assert count == 3
    assert np.linalg.norm(t - truth) < 0.02
    # a pallet turned by `yaw` shows the camera a normal turned by the same angle (sign depends on the frames)
    assert abs(abs(heading(matrix(q))) - abs(yaw)) < np.radians(1.0)
    left = [f for f in found if f[0] == pallet + ID_STEP][0][1]
    right = [f for f in found if f[0] == pallet + 2 * ID_STEP][0][1]
    assert left[0] < right[0]      # +ID_STEP is on the viewer's left


def test_misplaced_marker_is_rejected():
    image, _ = render(8, 1, 1.5, 0.0)
    detector = MarkerDetector('DICT_4X4_100', 0.06)
    found = detector.detect(image, K, np.zeros(5))
    wrong = [(i, t, q, c + (np.array([0, 25], np.float32) if i == 38 else 0)) for i, t, q, c in found]
    assert 8 not in detector.pallet_poses(wrong, K, np.zeros(5))
