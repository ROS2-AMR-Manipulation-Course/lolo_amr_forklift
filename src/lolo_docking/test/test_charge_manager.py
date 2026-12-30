"""Pure rules of scripts/charge_manager.py and its match with the configuration (no ROS graph needed)."""
import importlib.util
import math
import os
import sys

import yaml

HERE = os.path.dirname(__file__)
CONFIG = os.path.join(HERE, '..', 'config')
SCRIPTS = os.path.join(HERE, '..', 'scripts')
sys.path.insert(0, SCRIPTS)
spec = importlib.util.spec_from_file_location('charge_manager', os.path.join(SCRIPTS, 'charge_manager.py'))
cm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cm)
DATABASE = os.path.join(CONFIG, 'dock_database.yaml')


def test_debounce_needs_a_steady_current():
    d = cm.ChargeDebounce(0.5, 2.0)
    assert not d.update(0.0, 1.0)
    assert not d.update(1.5, 1.0)
    assert d.update(2.0, 1.0)
    assert not d.update(2.1, -0.5)           # a break starts the count again
    assert not d.update(3.0, 1.0)
    assert not d.update(4.9, 1.0)
    assert d.update(5.0, 1.0)


def test_debounce_ignores_missing_and_nan():
    d = cm.ChargeDebounce(0.5, 1.0)
    assert not d.update(0.0, None)
    assert not d.update(1.0, float('nan'))
    assert not d.update(2.0, 0.5)            # equal to the threshold is not charging


def test_retries():
    assert cm.retries_for(-1, 2) == 2
    assert cm.retries_for(0, 2) == 0
    assert cm.retries_for(3, 2) == 3
    assert cm.retries_for(-5, 2) == 0


def test_staging_faces_away_or_toward():
    away = cm.charging_staging((0.0, 0.0, math.pi), -1.25, True)
    assert (round(away[0], 3), round(away[1], 3), round(away[2], 3)) == (1.25, 0.0, 0.0)
    toward = cm.charging_staging((-0.15, 0.0, math.pi), -1.25, False)
    assert round(toward[0], 3) == 1.10 and round(abs(toward[2]), 3) == round(math.pi, 3)


def test_find_dock():
    front = cm.find_dock(DATABASE, 'charging_station_front')
    assert front['type'] == 'charging_front' and front['marker'] is None
    front2 = cm.find_dock(DATABASE, 'charging_station_2_front')
    assert front2['type'] == 'charging_front' and front2['marker'] is None
    for bad in ('pallet_8', 'nothing', 'charging_station'):      # the tail-first dock is not in the database
        try:
            cm.find_dock(DATABASE, bad)
        except ValueError:
            continue
        raise AssertionError(f'{bad} must be refused')


def test_servers_match_the_configuration():
    for name, file, plugin in (('docking_server', 'docking_server.yaml', 'charging_dock'),
                               ('docking_server_front', 'docking_server_front.yaml', 'charging_front')):
        with open(os.path.join(CONFIG, file)) as f:
            params = yaml.safe_load(f)[f'/**/{name}']['ros__parameters']
        assert plugin in params['dock_plugins']
        assert params[plugin]['staging_x_offset'] == cm.ChargeManagerDefaults.STAGING_OFFSET
        # facing away from the dock at the staging pose = reversing in = dock_backwards
        assert params['dock_backwards'] is cm.SERVERS[plugin]['away']


def test_should_retry():
    assert cm.should_retry('DOCKING', 'docking failed, error code 906', 1, 2)
    assert cm.should_retry('CONFIRMING', 'no steady charging current', 2, 2)
    assert not cm.should_retry('CONFIRMING', 'no steady charging current', 3, 2)       # retries used up
    assert not cm.should_retry('DOCKING', 'docking failed, error code 906', 1, 0)      # no retries asked for
    assert not cm.should_retry('DOCKING', 'cancelled', 1, 2)
    assert not cm.should_retry('DOCKING', 'docking server not available (dock_robot)', 1, 2)
