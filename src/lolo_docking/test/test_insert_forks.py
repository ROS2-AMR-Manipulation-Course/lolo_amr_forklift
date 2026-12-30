"""Start conditions and distance maths of scripts/insert_forks.py."""
import importlib.util
import math
import os
import sys

import pytest

SCRIPTS = os.path.join(os.path.dirname(__file__), '..', 'scripts')
sys.path.insert(0, SCRIPTS)     # insert_forks imports its neighbour dock_verified
spec = importlib.util.spec_from_file_location('insert_forks', os.path.join(SCRIPTS, 'insert_forks.py'))
f = importlib.util.module_from_spec(spec)
spec.loader.exec_module(f)

GOOD = [(0.0, 0.0, 1.47)] * 10
DOWN = [0.0, 0.0]


@pytest.mark.parametrize('angle_deg, side, distance', [(0.0, 0.0, 1.46), (1.0, 0.04, 1.2), (-2.0, -0.05, 0.9)])
def test_face_distance(angle_deg, side, distance):
    # pallet face centre at the origin, robot at (-distance, side) facing away from it
    heading = math.pi + math.radians(angle_deg)
    dx, dy = distance, -side
    px = math.cos(heading) * dx + math.sin(heading) * dy
    py = -math.sin(heading) * dx + math.cos(heading) * dy
    assert f.face_distance(math.radians(angle_deg), px, py) == pytest.approx(distance, abs=1e-6)


def test_start_allowed():
    assert f.start_problem(GOOD, DOWN, 0.0) is None


@pytest.mark.parametrize('readings, lift, speed, word', [
    (GOOD, [0.0, None], 0.0, 'unknown'),
    (GOOD, [0.03, 0.03], 0.0, 'not down'),
    (GOOD, DOWN, 0.05, 'moving'),
    ([(0.0, 0.0, 2.0)] * 10, DOWN, 0.0, 'distance'),
    ([(0.0, 0.0, 0.8)] * 10, DOWN, 0.0, 'distance'),
    ([(math.radians(1.5), 0.0, 1.47)] * 10, DOWN, 0.0, 'not aligned'),
    ([(0.0, 0.06, 1.47)] * 10, DOWN, 0.0, 'not aligned'),
])
def test_start_refused(readings, lift, speed, word):
    assert word in f.start_problem(readings, lift, speed)


def test_line_is_constant_while_reversing_straight():
    angle, side0, d0 = math.radians(0.8), -0.01, 1.47
    start = f.predicted_offset(angle, side0, d0)
    for travelled in (0.2, 0.4, 0.57):
        now = f.predicted_offset(angle, side0 + travelled * math.sin(angle), d0 - travelled)
        assert now == pytest.approx(start, abs=1e-4)


def test_stage_position():
    assert f.stage_position(0.045) == 0.0
    assert f.stage_position(0.0) == 0.0
    assert f.stage_position(1.465) == pytest.approx(0.71)
    assert f.stage_position(1.55) == pytest.approx(0.7525)


def test_start_at_a_raised_height():
    raised = [0.71, 0.712]
    assert f.start_problem(GOOD, raised, 0.0, f.stage_position(1.465)) is None
    assert 'at 0.710' in f.start_problem(GOOD, DOWN, 0.0, f.stage_position(1.465))      # still down: refuse
    assert 'not down' in f.start_problem(GOOD, raised, 0.0)                              # default = down: refuse
    assert 'at 0.710' in f.start_problem(GOOD, [0.71, 0.74], 0.0, 0.71)                 # stages differ by 0.03


def test_speed_profile_defaults_keep_the_tested_speed():
    for remaining in (1.0, 0.15, 0.05, 0.0):
        assert f.speed_profile(0.05, remaining, True) == 0.05
        assert f.speed_profile(0.05, remaining, False) == 0.05


def test_speed_profile_ramps_down_to_the_tested_speed():
    assert f.speed_profile(0.10, 1.0, True) == pytest.approx(0.10)       # far from the stop point: cruise
    assert f.speed_profile(0.10, f.SLOW_DISTANCE, True) == pytest.approx(0.10)
    assert f.speed_profile(0.10, f.SLOW_DISTANCE / 2, True) == pytest.approx(0.075)
    assert f.speed_profile(0.10, 0.0, True) == pytest.approx(f.SPEED)    # at the stop point: the tested speed
    assert f.speed_profile(0.10, -0.01, True) == pytest.approx(f.SPEED)  # never below it
    assert f.speed_profile(0.10, 0.01, False) == 0.10                    # a pull-out keeps its speed


def test_speed_profile_never_increases_towards_the_end():
    speeds = [f.speed_profile(0.15, r / 100, True) for r in range(100, -1, -1)]
    assert speeds == sorted(speeds, reverse=True)
    assert max(speeds) == pytest.approx(0.15) and min(speeds) == pytest.approx(f.SPEED)
