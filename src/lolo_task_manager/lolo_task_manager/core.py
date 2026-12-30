"""Mission queue and state machine (docs/12_TASK_MANAGER.md). No ROS.

The executor runs one action at a time:
    executor.start(kind, task, station, on_step, on_done)   kind 'task' or 'undock'
    executor.cancel()
on_step(text) reports progress; on_done(Outcome) is called once. All calls come from one thread.
"""
from collections import deque

from . import model as m


class TaskManagerCore:

    def __init__(self, executor, stations, time_limits, cancel_timeout, clock, on_change=lambda: None):
        """stations: {dock_id: {'undock_action', 'dock_type'}}. time_limits: {task type or 'undock': s, 0 = no limit}."""
        self.executor, self.stations, self.limits = executor, stations, time_limits
        self.cancel_timeout, self.clock, self.on_change = cancel_timeout, clock, on_change
        self.load = m.UNKNOWN           # until the operator confirms
        self.hold = False
        self.queue = deque()
        self.mission = None             # running
        self.last = None                # last finished, for the status
        self.at_charger = ''            # dock_id the robot is docked at after a charge
        self.step = self.message = ''
        self._count = 0
        self._token = 0                 # results of an older action are ignored
        self._deadline = None
        self._cancel = None             # None, 'operator' or 'timeout'

    # ---- requests ----------------------------------------------------------------------------
    @property
    def state(self):
        if self.hold:
            return m.HOLD
        return m.RUNNING if self.mission else m.IDLE

    def submit(self, tasks):
        """(accepted, mission id, message)."""
        if not tasks:
            return False, '', 'a mission needs at least one task'
        for task in tasks:
            problem = m.task_problem(task, self.stations)
            if problem:
                return False, '', problem
        # checked against the load expected when its turn comes; UNKNOWN is taken as EMPTY until confirmed
        expected = m.EMPTY if self.load == m.UNKNOWN else self.load
        for earlier in ([self.mission] if self.mission else []) + list(self.queue):
            expected = m.load_after_tasks(earlier.tasks[earlier.index:], expected)
        problem = m.sequence_problem(tasks, expected)
        if problem:
            return False, '', problem
        self._count += 1
        mission = m.Mission(f'mission-{self._count}', list(tasks))
        self.queue.append(mission)
        note = {m.HOLD: ' (the manager is in HOLD)'}.get(self.state, '')
        if self.load == m.UNKNOWN:
            note += ' (waiting: confirm the load state)'
        self._changed(f'{mission.id} queued')
        self.tick()
        return True, mission.id, f'queued{note}'

    def cancel(self, mission_id):
        for mission in self.queue:
            if mission.id == mission_id:
                self.queue.remove(mission)
                mission.state = m.CANCELLED
                self._changed(f'{mission_id} removed from the queue')
                return True, 'removed from the queue'
        if not self.mission or self.mission.id != mission_id:
            return False, f'no queued or running mission {mission_id!r}'
        if self._cancel:
            return True, 'already cancelling'
        self._start_cancel('operator')
        return True, 'cancelling: waiting for the running action to stop'

    def reset_hold(self):
        if not self.hold:
            return False, 'not in HOLD'
        if self.load == m.UNKNOWN:
            return False, 'the load state is UNKNOWN: look at the forks and confirm it first'
        self.hold = False
        self._changed('hold reset')
        self.tick()
        return True, 'hold reset'

    def confirm_load(self, load):
        if self.mission:
            return False, 'refused while a mission is running'
        self.load = load
        self._changed(f'operator confirmed the load: {load}')
        self.tick()
        return True, f'load is {load}'

    # ---- progress ----------------------------------------------------------------------------
    def tick(self):
        """Start the next mission, and watch the time limits. Call regularly."""
        if self.mission and self._deadline is not None and self.clock() > self._deadline:
            if self._cancel:            # the cancelled action never answered
                self._token += 1
                self._finish_action(m.Outcome('lost', self.step, 'the action did not stop: check the robot'))
            else:
                self._start_cancel('timeout')
        if self.mission or self.hold or not self.queue or self.load == m.UNKNOWN:
            return
        self.mission = self.queue.popleft()
        self.mission.state = m.RUNNING
        problem = m.sequence_problem(self.mission.tasks, self.load)
        if problem:
            self._end_mission(m.FAILED, problem)
            return
        self._start_task()

    def _start_task(self):
        task = self.mission.tasks[self.mission.index]
        if self.at_charger:             # every task moves the robot: leave the charger first
            self.mission.task_states[self.mission.index] = m.UNDOCKING
            self._run('undock', task, self.stations[self.at_charger], self.limits['undock'])
        else:
            self.mission.task_states[self.mission.index] = m.RUNNING
            self._run('task', task, self.stations.get(task.dock_id), self.limits[task.type])

    def _run(self, kind, task, station, limit):
        self._token += 1
        token = self._token
        self._cancel = None
        self.step = ''
        self._deadline = self.clock() + limit if limit > 0 else None
        self._kind = kind
        self._changed(f'{self.mission.id}: {"undocking before " if kind == "undock" else ""}{task.type} {task.dock_id}')

        def on_step(text):
            if token == self._token and text != self.step:
                self.step = text
                self._changed(self.message)

        def on_done(outcome):
            if token == self._token:
                self._token += 1
                self._finish_action(outcome)

        self.executor.start(kind, task, station, on_step, on_done)

    def _start_cancel(self, reason):
        self._cancel = reason
        self._deadline = self.clock() + self.cancel_timeout
        self.mission.task_states[self.mission.index] = m.CANCELLING
        self._changed('cancelling' if reason == 'operator' else 'time limit reached: cancelling')
        self.executor.cancel()

    def _finish_action(self, outcome):
        mission, index, cancel = self.mission, self.mission.index, self._cancel
        task = mission.tasks[index]
        self._deadline = self._cancel = None

        if self._kind == 'undock':
            # cleared also when it failed: a station that refuses the undock must not block every later task
            self.at_charger = ''
            if outcome.kind == 'lost':
                self.load = m.UNKNOWN
            if outcome.kind == 'ok' and not cancel:
                self._start_task()
                return
        else:
            self.load = m.load_after(task.type, outcome, self.load)
            if task.type == 'charge' and outcome.kind == 'ok':
                self.at_charger = task.dock_id

        if cancel == 'operator' and outcome.kind != 'lost':
            mission.task_states[index] = m.SUCCEEDED if self._kind == 'task' and outcome.kind == 'ok' else m.CANCELLED
            self._end_mission(m.CANCELLED, f'{mission.id} cancelled; the robot is not moved further')
            return
        if outcome.kind != 'ok' or cancel:
            mission.task_states[index] = m.FAILED
            what = 'undocking' if self._kind == 'undock' else f'{task.type} {task.dock_id}'
            why = 'time limit reached' if cancel == 'timeout' else (outcome.message or outcome.kind)
            self._end_mission(m.FAILED, f'{what.strip()} failed: {why}')
            return
        mission.task_states[index] = m.SUCCEEDED
        if index + 1 < len(mission.tasks):
            mission.index += 1
            self._start_task()
            return
        self._end_mission(m.SUCCEEDED, f'{mission.id} succeeded')

    def _end_mission(self, state, message):
        self.mission.state = state
        self.last, self.mission = self.mission, None
        if state == m.FAILED or self.load == m.UNKNOWN:
            self.hold = True
        self._changed(message)
        self.tick()

    def _changed(self, message):
        self.message = message
        self.on_change()

    def snapshot(self):
        """Values of the status message."""
        mission = self.mission or self.last
        task = mission.tasks[mission.index] if mission else None
        return dict(manager_state=self.state, load_state=self.load,
                    mission_id=mission.id if mission else '', mission_state=mission.state if mission else '',
                    task_index=mission.index if mission else 0, task_count=len(mission.tasks) if mission else 0,
                    task_type=task.type if task else '',
                    task_state=mission.task_states[mission.index] if mission else '',
                    step=self.step if self.mission else '', message=self.message,
                    queued_ids=[queued.id for queued in self.queue])
