"""Contact rule of scripts/sim_charger.py and its match with the configuration (no ROS graph needed)."""
import importlib.util
import math
import os

import yaml

HERE = os.path.dirname(__file__)
CONFIG = os.path.join(HERE, '..', 'config')
spec = importlib.util.spec_from_file_location('sim_charger', os.path.join(HERE, '..', 'scripts', 'sim_charger.py'))
charger = importlib.util.module_from_spec(spec)
spec.loader.exec_module(charger)


def contact(x=-1.46, y=0.0, yaw_deg=0.0):
    yaw = math.radians(yaw_deg)
    return charger.at_contact(x, y, math.cos(yaw), math.sin(yaw), 1.46, 0.05, 5.0)


def test_contact_limits():
    assert contact()
    assert contact(x=-1.42, y=0.04, yaw_deg=4.0)
    assert not contact(x=-1.60)
    assert not contact(y=0.08)
    assert not contact(yaw_deg=8.0)


def test_marker_normal():
    # marker Z turned onto base +x: rotation of 90 deg about y
    half = math.sqrt(0.5)
    nx, ny = charger.marker_normal(0.0, half, 0.0, half)
    assert (round(nx, 6), round(ny, 6)) == (1.0, 0.0)


def test_configuration():
    with open(os.path.join(CONFIG, 'docking_server.yaml')) as f:
        params = yaml.safe_load(f)['/**/docking_server']['ros__parameters']
    with open(os.path.join(CONFIG, 'dock_database.yaml')) as f:
        docks = yaml.safe_load(f)['docks']
    plugin = params['charging_dock']        # the tail-first plugin stays in the server; its docks were removed
    assert 'charging_station' not in docks and 'charging_station_2' not in docks
    assert -plugin['external_detection_translation_x'] == 1.46
    assert charger.CHARGING_CURRENT > plugin['charging_threshold'] > charger.IDLE_CURRENT


def test_front_contact():
    target = charger.FRONT_POSE
    assert charger.at_pose(-0.15, 0.0, 3.14159, target, 0.05, 5.0)
    assert charger.at_pose(-0.12, 0.03, -3.10, target, 0.05, 5.0)      # yaw wraps at +-pi
    assert not charger.at_pose(0.0, 0.0, 3.14159, target, 0.05, 5.0)
    assert not charger.at_pose(-0.15, 0.0, 3.0, target, 0.05, 5.0)


def test_front_configuration():
    with open(os.path.join(CONFIG, 'docking_server_front.yaml')) as f:
        params = yaml.safe_load(f)['/**/docking_server_front']['ros__parameters']
    with open(os.path.join(CONFIG, 'dock_database.yaml')) as f:
        docks = yaml.safe_load(f)['docks']
    plugin = params['charging_front']
    assert params['dock_backwards'] is False
    assert params['dock_plugins'] == ['charging_front']
    assert docks['charging_station_front']['type'] == 'charging_front'
    assert tuple(docks['charging_station_front']['pose']) == charger.FRONT_POSE
    assert plugin['use_external_detection_pose'] is False and plugin['staging_yaw_offset'] == 0.0
    assert charger.CHARGING_CURRENT > plugin['charging_threshold'] > charger.IDLE_CURRENT
