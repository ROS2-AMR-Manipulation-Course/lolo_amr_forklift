"""Dock database, limits and log parsing of scripts/docking_manager.py (no ROS graph needed)."""
import importlib.util
import os

import pytest

SCRIPTS = os.path.join(os.path.dirname(__file__), '..', 'scripts')
spec = importlib.util.spec_from_file_location('docking_manager', os.path.join(SCRIPTS, 'docking_manager.py'))
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
DATABASE = os.path.join(os.path.dirname(__file__), '..', 'config', 'dock_database.yaml')


def write(tmp_path, text):
    path = tmp_path / 'docks.yaml'
    path.write_text(text)
    return str(path)


def test_footprint_length_is_independent_of_the_pose():
    empty = m.footprint_points(1.16, -1.31, 0.51)
    loaded = m.footprint_points(1.16, -1.56, 0.51)
    turned = [(3.0 - y, 2.0 + x) for x, y in loaded]
    assert m.footprint_length(empty) == pytest.approx(2.47)
    assert m.footprint_length(turned) == pytest.approx(2.72)
    assert m.footprint_length([]) == 0.0


def test_project_database():
    info = m.load_dock_info(DATABASE, 'pallet_8')
    assert (info['marker'], info['type']) == (8, 'pallet_dock')
    assert m.lift_problem(info['lift'], 0.13, 0.30) is None


def test_marker_is_slot_independent(tmp_path):
    path = write(tmp_path, 'docks:\n  a: {id: "38", lift: 0.2, type: pallet_dock}\n')
    assert m.load_dock_info(path, 'a')['marker'] == 8


@pytest.mark.parametrize('text, fragment', [
    ('docks:\n  a: {id: "8", lift: 0.15}\n', 'not in the dock database'),     # asked for b
    ('docks:\n  b: {lift: 0.15}\n', 'no numeric marker'),
    ('docks:\n  b: {id: "x", lift: 0.15}\n', 'no numeric marker'),
    ('docks:\n  b: {id: "8"}\n', 'no lift height'),
    ('docks:\n  b: {id: "8", lift: high}\n', 'must be a number'),
    ('', 'not in the dock database'),
    ('docks: [', 'cannot read'),
])
def test_bad_database(tmp_path, text, fragment):
    with pytest.raises(ValueError, match=fragment):
        m.load_dock_info(write(tmp_path, text), 'b')


def test_missing_file():
    with pytest.raises(ValueError, match='cannot read'):
        m.load_dock_info('/nonexistent/docks.yaml', 'pallet_8')


@pytest.mark.parametrize('height, ok', [(0.045, False), (0.12, False), (0.13, True), (0.15, True), (0.30, True), (0.31, False)])
def test_lift_limits(height, ok):
    assert (m.lift_problem(height, 0.13, 0.30) is None) is ok


def test_inserted_distance():
    text = '[INFO] [1.0] [insert_forks]: inserting 1.150 m\n[INFO] [2.0] [insert_forks]: INSERTED 1.155 m. to pull out: ros2 run lolo_docking insert_forks.py --retract 1.155\n'
    assert m.inserted_distance(text) == 1.155
    assert m.inserted_distance('[ERROR] [insert_forks]: STOPPED after 0.400 m: x') is None
    assert m.inserted_distance('') is None


@pytest.mark.parametrize('distance, ok', [(1.155, True), (1.30, True), (1.31, False), (0.0, False), (None, False)])
def test_retract_limits(distance, ok):
    assert (m.retract_problem(distance) is None) is ok


def test_last_message():
    text = '[INFO] [1.0] [dock_verified]: first\n[ERROR] [2.0] [dock_verified]: DOCKING NOT VERIFIED: do not insert the forks\nnoise\n'
    assert m.last_message(text) == 'DOCKING NOT VERIFIED: do not insert the forks'
    assert m.last_message('nothing') == ''


def test_beam_height_defaults_to_the_floor(tmp_path):
    info = m.load_dock_info(write(tmp_path, 'docks:\n  a: {id: "8", lift: 0.15}\n'), 'a')
    assert info['beam_height'] == 0.0
    assert m.approach_height(info['beam_height']) is None          # forks stay down for a floor pallet
    assert m.carry_height(0.15, 0.0) == pytest.approx(0.15)


def test_beam_height_is_read(tmp_path):
    info = m.load_dock_info(write(tmp_path, 'docks:\n  a: {id: "11", lift: 1.55, beam_height: 1.40}\n'), 'a')
    assert info['beam_height'] == 1.40
    assert m.approach_height(1.40) == pytest.approx(1.465)
    assert m.carry_height(1.55, 1.40) == pytest.approx(0.15)


@pytest.mark.parametrize('value', ['high', -0.1, '[1]'])
def test_beam_height_must_be_a_number(tmp_path, value):
    with pytest.raises(ValueError, match='beam_height'):
        m.load_dock_info(write(tmp_path, f'docks:\n  a: {{id: "8", lift: 0.15, beam_height: {value}}}\n'), 'a')


@pytest.mark.parametrize('lift, beam, ok', [
    (0.15, 0.0, True), (0.31, 0.0, False), (0.10, 0.0, False),     # floor pick: unchanged limits
    (1.55, 1.40, True), (1.44, 1.40, False), (1.75, 1.40, False),  # rise above the beam is 0.13 to 0.30 m
    (2.10, 1.95, False),                                           # rise fine, above the usable fork height
    (2.00, 1.85, True),
])
def test_pick_problem(lift, beam, ok):
    assert (m.pick_problem(lift, beam, 0.13, 0.30, 2.0) is None) is ok


def test_pick_problem_wording():
    assert 'above the beam' in m.pick_problem(1.44, 1.40, 0.13, 0.30, 2.0)
    assert 'above the beam' not in m.pick_problem(0.31, 0.0, 0.13, 0.30, 2.0)
    assert 'highest usable' in m.pick_problem(2.10, 1.95, 0.13, 0.30, 2.0)


def test_rack_steps_wrap_the_floor_steps():
    steps = m.STEPS_RACK
    assert [s for s in steps if s not in ('RAISING', 'LOWERING')] == m.STEPS
    assert steps.index('NAVIGATING') < steps.index('RAISING') < steps.index('DOCKING')
    assert steps[-1] == 'LOWERING' and steps.index('CARRYING_OUT') < steps.index('LOWERING')


@pytest.mark.parametrize('dock, marker', [('pick_A12E_L1', 11), ('pick_A21E_L1', 12), ('pick_A41W_L1', 15),
                                           ('pick_B22E_L1', 19), ('pick_B32W_L1', 21)])
def test_level_1_rack_picks(dock, marker):
    info = m.load_dock_info(DATABASE, dock)
    assert info['marker'] == marker and info['beam_height'] == 1.40 and info['operation'] == 'pick'
    assert m.pick_problem(info['lift'], info['beam_height'], 0.13, 0.30, 2.0) is None
    assert m.approach_height(info['beam_height']) == pytest.approx(1.465)
    assert m.carry_height(info['lift'], info['beam_height']) == pytest.approx(0.15)
    # same geometry as a floor pick: the reference is 2.06 m ahead of the pose along the approach direction
    (x, y, yaw), (rx, ry, ryaw) = info['pose'], info['reference']
    assert ryaw == yaw and (rx - x, ry - y) == pytest.approx((2.06 * round(__import__('math').cos(yaw), 3),
                                                              2.06 * round(__import__('math').sin(yaw), 3)), abs=0.01)


def test_speed_parameters_are_in_the_yaml_and_the_script():
    import re
    import yaml
    with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'docking_manager.yaml')) as stream:
        params = yaml.safe_load(stream)['/**/docking_manager']['ros__parameters']
    source = open(os.path.join(SCRIPTS, 'docking_manager.py')).read()
    for name in ('insert_speed', 'retract_speed'):
        assert 0 < params[name] <= 0.15          # the script refuses more; 0.05 is the tested value
        assert re.search(rf"declare_parameter\('{name}', 0.05\)", source)


def test_drop_without_id_is_allowed_but_a_pick_needs_one(tmp_path):
    drop = m.load_dock_info(write(tmp_path, 'docks:\n  d: {lift: 0.045, operation: drop, slot: [1, 2, 0]}\n'), 'd')
    assert drop['marker'] is None and drop['operation'] == 'drop'
    with pytest.raises(ValueError, match='numeric marker'):
        m.load_dock_info(write(tmp_path, 'docks:\n  d: {lift: 0.045, operation: drop, slot: [1, 2, 0], id: x}\n'), 'd')
    with pytest.raises(ValueError, match='numeric marker'):
        m.load_dock_info(write(tmp_path, 'docks:\n  d: {lift: 0.15}\n'), 'd')


def test_v2_drops_have_no_id_and_dev_drops_keep_theirs():
    for name in ('drop_rack_A41W', 'drop_rack_A41E', 'drop_rack_B41W', 'drop_rack_B41E',
                 'drop_OUT1', 'drop_OUT2', 'drop_OUT3', 'drop_OUT4'):
        assert m.load_dock_info(DATABASE, name)['marker'] is None
    assert m.load_dock_info(DATABASE, 'drop_slot_1')['marker'] == 8


def test_unchecked_drop_steps():
    assert 'CHECKING' in m.STEPS_DROP and 'CHECKING' not in m.STEPS_DROP_UNCHECKED
    assert m.STEPS_DROP_UNCHECKED[-1] == 'EXITING'



def test_drop_steps():
    assert m.drop_steps(False, True) == m.STEPS_DROP
    assert m.drop_steps(False, False) == m.STEPS_DROP_UNCHECKED
    rack = m.drop_steps(True, False)
    assert rack.index('GATE') < rack.index('RAISING') < rack.index('DOCKING') < rack.index('LOWERING')
    assert rack.index('EXITING') < rack.index('STOWING') == len(rack) - 1
    assert m.drop_steps(True, True)[-1] == 'CHECKING'


@pytest.mark.parametrize('lift, beam, ok', [
    (0.045, 0.0, True), (0.06, 0.0, True), (0.07, 0.0, False),         # floor: unchanged rule
    (1.465, 1.40, True), (1.445, 1.40, True), (1.48, 1.40, True),      # 0.045 to 0.08 m above the beam
    (1.40, 1.40, False), (1.55, 1.40, False),
    (2.10, 1.95, False),                                               # rise ok, carry height 2.10 above 2.0
])
def test_drop_problem(lift, beam, ok):
    assert (m.drop_problem(lift, beam, 2.0) is None) is ok


def test_drop_heights():
    assert m.drop_approach_height(0.0) is None
    assert m.drop_approach_height(1.40) == pytest.approx(1.55)
    assert m.drop_release_limit(0.045, 0.0) == m.RELEASE_MAX
    assert m.drop_release_limit(1.465, 1.40) == pytest.approx(1.485)


@pytest.mark.parametrize('dock, x', [('drop_rack_A41E_L1', 11.735), ('drop_rack_B41W_L1', 22.285), ('drop_rack_B41E_L1', 23.485)])
def test_level_1_drops(dock, x):
    info = m.load_dock_info(DATABASE, dock)
    assert info['operation'] == 'drop' and info['marker'] is None and info['beam_height'] == 1.40
    assert m.drop_problem(info['lift'], info['beam_height'], 2.0) is None
    assert info['slot'] == pytest.approx((x, -1.3, -1.5708)) and info['pose'] == pytest.approx((x, -1.3 + 0.905, -1.5708))
    # the floor drop of the same slot has the same pose
    floor = m.load_dock_info(DATABASE, dock.replace('_L1', ''))
    assert floor['pose'] == pytest.approx(info['pose']) and floor['beam_height'] == 0.0
