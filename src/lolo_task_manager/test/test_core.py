"""model.py and core.py with a fake executor (no ROS)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from lolo_task_manager import model as m                    # noqa: E402
from lolo_task_manager.core import TaskManagerCore          # noqa: E402

STATION = 'charging_station_front'
GOTO = m.Task('goto', pose=('map', 1.0, 2.0, 0.0, 1.0))
PICK, DROP, CHARGE = m.Task('pick', 'pallet_8'), m.Task('drop', 'drop_slot_1'), m.Task('charge', STATION)


class Fake:
    def __init__(self):
        self.calls, self.cancels, self.done = [], 0, None

    def start(self, kind, task, station, on_step, on_done):
        self.calls.append((kind, task.type))
        self.step, self.done = on_step, on_done

    def cancel(self):
        self.cancels += 1

    def end(self, kind='ok', step='', message=''):
        self.done(m.Outcome(kind, step, message))


class Rig:
    def __init__(self, load=m.EMPTY):
        self.time = 0.0
        self.fake = Fake()
        limits = dict(goto=100, pick=100, drop=100, charge=100, undock=50)
        self.core = TaskManagerCore(self.fake, {STATION: {'undock_action': 'u', 'dock_type': 't'}}, limits, 30,
                                    clock=lambda: self.time)
        if load != m.UNKNOWN:
            self.core.confirm_load(load)

    def submit(self, *tasks):
        accepted, mission_id, message = self.core.submit(list(tasks))
        assert accepted, message
        return mission_id


@pytest.mark.parametrize('tasks, ok', [
    ([PICK, DROP, CHARGE], True), ([GOTO], True), ([DROP], False), ([PICK, GOTO], False),
    ([PICK, PICK], False), ([PICK, CHARGE], False), ([], False)])
def test_sequence_check(tasks, ok):
    assert Rig().core.submit(tasks)[0] is ok


@pytest.mark.parametrize('task', [
    m.Task('fly'), m.Task('pick'), m.Task('charge', 'elsewhere'), m.Task('goto'),
    m.Task('goto', pose=('odom', 0.0, 0.0, 0.0, 1.0)), m.Task('goto', pose=('map', float('nan'), 0.0, 0.0, 1.0)),
    m.Task('goto', pose=('map', 0.0, 0.0, 0.0, 0.0))])
def test_bad_task(task):
    assert not Rig().core.submit([task])[0]


def test_nothing_runs_until_the_load_is_confirmed():
    rig = Rig(load=m.UNKNOWN)
    rig.submit(PICK)
    rig.core.tick()
    assert rig.fake.calls == []
    rig.core.confirm_load(m.EMPTY)
    assert rig.fake.calls == [('task', 'pick')]


def test_drop_alone_after_confirming_loaded():
    rig = Rig(load=m.LOADED)
    rig.submit(DROP)
    assert rig.fake.calls == [('task', 'drop')]


def test_missions_run_in_order():
    rig = Rig()
    rig.submit(PICK)
    rig.submit(DROP)                        # valid because the pick is queued before it
    assert rig.fake.calls == [('task', 'pick')]
    rig.fake.end()
    assert rig.fake.calls[-1] == ('task', 'drop')
    rig.fake.end()
    assert rig.core.state == m.IDLE and rig.core.load == m.EMPTY


def test_failure_stops_and_holds():
    rig = Rig()
    rig.submit(PICK, DROP)
    rig.submit(GOTO)
    rig.fake.end('failed', 'DOCKING')
    assert rig.core.state == m.HOLD and rig.core.load == m.EMPTY
    assert rig.core.last.state == m.FAILED and rig.fake.calls == [('task', 'pick')]
    assert rig.core.reset_hold()[0]
    assert rig.fake.calls[-1] == ('task', 'goto')


@pytest.mark.parametrize('task, step, load', [
    ('pick', s, m.EMPTY) for s in ('VALIDATING', 'NAVIGATING', 'DOCKING', 'CORRECTING')] + [
    ('pick', s, m.UNKNOWN) for s in ('INSERTING', 'LIFTING', 'CARRYING_OUT', '', 'NEW_STEP')] + [
    ('drop', s, m.LOADED) for s in ('VALIDATING', 'NAVIGATING', 'GATE', 'DOCKING')] + [
    ('drop', s, m.UNKNOWN) for s in ('LOWERING', 'EXITING', '')] + [('drop', 'CHECKING', m.EMPTY)])
def test_load_table(task, step, load):
    start = m.EMPTY if task == 'pick' else m.LOADED
    assert m.load_after(task, m.Outcome('failed', step), start) == load
    assert m.load_after(task, m.Outcome('lost'), start) == m.UNKNOWN
    assert m.load_after(task, m.Outcome('rejected'), start) == start


def test_unknown_load_blocks_reset():
    rig = Rig()
    rig.submit(PICK)
    rig.fake.end('failed', 'LIFTING')
    assert rig.core.load == m.UNKNOWN and not rig.core.reset_hold()[0]
    rig.core.confirm_load(m.LOADED)
    assert rig.core.reset_hold()[0]


def test_undock_before_the_next_task():
    rig = Rig()
    rig.submit(CHARGE, GOTO)
    rig.fake.end()
    assert rig.fake.calls[-1] == ('undock', 'goto')
    rig.fake.end()
    assert rig.fake.calls[-1] == ('task', 'goto')
    rig.fake.end()
    assert rig.core.last.state == m.SUCCEEDED


def test_failed_undock_fails_once_and_does_not_block_forever():
    rig = Rig()
    rig.submit(CHARGE)
    rig.fake.end()
    rig.submit(GOTO)
    rig.fake.end('failed', message='not in the dock')
    assert rig.core.state == m.HOLD
    rig.core.reset_hold()
    rig.submit(GOTO)
    assert rig.fake.calls[-1] == ('task', 'goto')


def test_cancel_waits_for_the_result():
    rig = Rig()
    mission = rig.submit(PICK)
    queued = rig.submit(DROP)
    assert rig.core.cancel(queued)[0]
    assert rig.core.cancel(mission)[0]
    assert rig.fake.cancels == 1 and rig.core.state == m.RUNNING
    assert not rig.core.confirm_load(m.EMPTY)[0]        # refused while running
    rig.fake.end('failed', 'DOCKING')
    assert rig.core.last.state == m.CANCELLED and rig.core.state == m.IDLE


def test_cancel_during_insertion_holds():
    rig = Rig()
    rig.core.cancel(rig.submit(PICK))
    rig.fake.end('failed', 'INSERTING')
    assert rig.core.state == m.HOLD and rig.core.load == m.UNKNOWN


def test_cancel_without_result():
    rig = Rig()
    rig.core.cancel(rig.submit(PICK))
    late = rig.fake.done
    rig.time = 31
    rig.core.tick()
    assert rig.core.state == m.HOLD and rig.core.load == m.UNKNOWN
    late(m.Outcome('ok'))                               # a late answer changes nothing
    assert rig.core.load == m.UNKNOWN


def test_no_time_limit():
    rig = Rig()
    rig.core.limits['goto'] = 0.0
    rig.submit(GOTO)
    rig.time = 1e6
    rig.core.tick()
    assert rig.fake.cancels == 0 and rig.core.state != m.HOLD
    rig.fake.end('ok')
    assert rig.core.last.state == m.SUCCEEDED


def test_time_limit():
    rig = Rig()
    rig.submit(GOTO)
    rig.time = 101
    rig.core.tick()
    assert rig.fake.cancels == 1
    rig.fake.end('failed')
    assert rig.core.last.state == m.FAILED and 'time limit' in rig.core.message
