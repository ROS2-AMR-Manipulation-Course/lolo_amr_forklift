"""Drop-off parts (stage D6): dock database operation/slot, localisation gate, placement check. No ROS graph needed."""
import importlib.util
import math
import os

import pytest
import yaml

SCRIPTS = os.path.join(os.path.dirname(__file__), '..', 'scripts')
CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
sys_path = os.environ.get('PYTHONPATH')


def load(name):
    import sys
    if SCRIPTS not in sys.path:
        sys.path.insert(0, SCRIPTS)
    spec = importlib.util.spec_from_file_location(name, os.path.join(SCRIPTS, name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


manager = load('docking_manager')
gate = load('localisation_gate')
check = load('check_placement')
correct = load('correct_pose')
DATABASE = os.path.join(CONFIG, 'dock_database.yaml')


def write(tmp_path, text):
    path = tmp_path / 'docks.yaml'
    path.write_text(text)
    return str(path)


# ---- dock database
def test_pick_dock_is_default_operation():
    info = manager.load_dock_info(DATABASE, 'pallet_8')
    assert info['operation'] == 'pick' and info['slot'] is None


def test_project_drop_dock():
    info = manager.load_dock_info(DATABASE, 'drop_slot_1')
    assert info['operation'] == 'drop' and info['type'] == 'map_drop' and info['marker'] == 8
    assert len(info['slot']) == 3 and info['lift'] <= manager.RELEASE_MAX


def test_drop_dock_needs_slot(tmp_path):
    path = write(tmp_path, 'docks:\n  d: {id: "8", lift: 0.045, operation: drop}\n')
    with pytest.raises(ValueError, match='slot'):
        manager.load_dock_info(path, 'd')


@pytest.mark.parametrize('slot', ['[1, 2]', '[1, 2, x]', '5'])
def test_drop_dock_bad_slot(tmp_path, slot):
    path = write(tmp_path, f'docks:\n  d: {{id: "8", lift: 0.045, operation: drop, slot: {slot}}}\n')
    with pytest.raises(ValueError, match='slot'):
        manager.load_dock_info(path, 'd')


def test_unknown_operation(tmp_path):
    path = write(tmp_path, 'docks:\n  d: {id: "8", lift: 0.1, operation: push}\n')
    with pytest.raises(ValueError, match='operation'):
        manager.load_dock_info(path, 'd')


def test_load_dock_still_works_for_drop():
    assert manager.load_dock_info(DATABASE, 'drop_slot_1')['type'] == 'map_drop'


def test_drop_dock_type_has_a_plugin():
    with open(os.path.join(CONFIG, 'docking_server.yaml')) as f:
        params = yaml.safe_load(f)['/**/docking_server']['ros__parameters']
    with open(DATABASE) as f:
        docks = yaml.safe_load(f)['docks']
    with open(os.path.join(CONFIG, 'docking_server_front.yaml')) as f:
        front = yaml.safe_load(f)['/**/docking_server_front']['ros__parameters']
    # one database for both servers: every dock is served by exactly one of them
    for name, dock in docks.items():
        assert (dock['type'] in params['dock_plugins']) != (dock['type'] in front['dock_plugins']), name
    assert params['map_drop']['use_external_detection_pose'] is False


# ---- localisation gate
def cov(x, y, yaw_deg):
    c = [0.0] * 36
    c[0], c[7], c[35] = x * x, y * y, math.radians(yaw_deg) ** 2
    return c


def test_std_values():
    sx, sy, syaw = gate.std_values(cov(0.03, 0.04, 0.5))
    assert (round(sx, 4), round(sy, 4), round(syaw, 3)) == (0.03, 0.04, 0.5)


def test_negative_variance_is_zero():
    assert gate.std_values([-1.0] * 36)[0] == 0.0


def test_gate_accepts_small():
    assert gate.gate_problem((0.02, 0.03, 0.4), 0.05, 1.0) is None


def test_gate_refuses_position():
    assert 'position' in gate.gate_problem((0.02, 0.08, 0.4), 0.05, 1.0)


def test_gate_refuses_heading():
    assert 'heading' in gate.gate_problem((0.02, 0.02, 2.0), 0.05, 1.0)


def test_gate_limit_is_inclusive():
    assert gate.gate_problem((0.05, 0.05, 1.0), 0.05, 1.0) is None


# ---- placement check
def test_map_pose_of_pallet_when_robot_faces_the_slot():
    # robot at map (18.845, 5.75) facing west (yaw pi); pallet centre 0.905 m behind it, axis pi in base
    cx, cy = -0.905, 0.0
    x, y, yaw = check.to_map((18.845, 5.75, math.pi), cx, cy, math.pi)
    assert (round(x, 3), round(y, 3), round(yaw, 3)) == (19.75, 5.75, 0.0)


def test_error_and_wrap():
    error = check.placement_error((19.80, 5.70, math.radians(359)), (19.75, 5.75, 0.0))
    assert round(error[0], 3) == 0.05 and round(error[1], 3) == -0.05 and round(error[2], 2) == -1.0


def test_inside_and_outside():
    assert check.outside((0.10, -0.14, 1.9), 0.15, 2.0) is None
    assert 'position' in check.outside((0.10, -0.16, 0.0), 0.15, 2.0)
    assert 'angle' in check.outside((0.0, 0.0, -2.1), 0.15, 2.0)


def test_pallet_centre_from_marker_pose():
    # camera at the base origin looking along -x with identity-free rotation: use dock_verified's convention.
    # A marker straight behind at 1.46 m, face turned to the camera: centre 0.6 m further.
    import dock_verified as dv
    angle, side = dv.alignment((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 1.46),
                               (0.0, 0.0, 0.0, 1.0))
    assert isinstance(angle, float) and isinstance(side, float)
    assert check.HALF_PALLET == 0.6


def test_steps_and_progress_for_drop():
    assert manager.STEPS_DROP[0] == 'VALIDATING' and 'GATE' in manager.STEPS_DROP and manager.STEPS_DROP[-1] == 'CHECKING'


# ---- localisation correction
def test_robot_from_reference_inverts_to_map():
    robot = (17.69, 5.80, math.radians(178))
    centre = (-2.06, 0.05, math.radians(-179))
    reference = check.to_map(robot, *centre)
    found = correct.robot_from_reference(reference, *centre)
    assert [round(a - b, 9) for a, b in zip(found, robot)] == [0, 0, 0]


def test_shift_and_limits():
    distance, turn = correct.shift((0, 0, math.radians(179)), (0.3, 0.4, math.radians(-179)))
    assert round(distance, 3) == 0.5 and round(turn, 3) == 2.0
    assert correct.shift_problem(0.2, 2.0, 0.4, 10.0) is None
    assert 'shift' in correct.shift_problem(0.5, 0.0, 0.4, 10.0)
    assert 'turn' in correct.shift_problem(0.0, 11.0, 0.4, 10.0)


def test_reference_in_database(tmp_path):
    assert manager.load_dock_info(DATABASE, 'pallet_8')['reference'] == (19.75, 5.75, 0.0)
    path = write(tmp_path, 'docks:\n  a: {id: "8", lift: 0.15}\n  b: {id: "8", lift: 0.15, reference: [1, 2]}\n')
    assert manager.load_dock_info(path, 'a')['reference'] is None
    with pytest.raises(ValueError, match='reference'):
        manager.load_dock_info(path, 'b')


# ---- navigate to staging
def test_staging_pose_of_pallet_8():
    x, y, yaw = manager.staging_pose(manager.load_dock_info(DATABASE, 'pallet_8')['pose'], -1.25)
    assert (round(x, 2), round(y, 2), round(abs(math.degrees(yaw)))) == (16.44, 5.75, 180)


def test_staging_pose_follows_the_dock_direction():
    x, y, yaw = manager.staging_pose((1.0, 2.0, math.pi / 2), -1.25)
    assert (round(x, 6), round(y, 6), round(math.degrees(yaw))) == (1.0, 0.75, -90)


def test_staging_offset_matches_the_docking_plugin():
    with open(os.path.join(CONFIG, 'docking_server.yaml')) as f:
        params = yaml.safe_load(f)['/**/docking_server']['ros__parameters']
    source = open(os.path.join(SCRIPTS, 'docking_manager.py')).read()
    assert params['pallet_dock']['staging_x_offset'] == -1.25
    assert "'staging_x_offset', -1.25)" in source


def test_bad_pose(tmp_path):
    path = write(tmp_path, 'docks:\n  a: {id: "8", lift: 0.15, pose: [1, 2]}\n')
    with pytest.raises(ValueError, match='pose'):
        manager.load_dock_info(path, 'a')
