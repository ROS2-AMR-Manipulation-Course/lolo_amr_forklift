"""Tasks, states and load rules of the task manager (docs/12_TASK_MANAGER.md). No ROS."""
from dataclasses import dataclass, field

TASK_TYPES = ('goto', 'pick', 'drop', 'charge')

UNKNOWN, EMPTY, LOADED = 'UNKNOWN', 'EMPTY', 'LOADED'
IDLE, RUNNING, HOLD = 'IDLE', 'RUNNING', 'HOLD'
QUEUED, SUCCEEDED, FAILED, CANCELLED = 'QUEUED', 'SUCCEEDED', 'FAILED', 'CANCELLED'
PENDING, UNDOCKING, CANCELLING = 'PENDING', 'UNDOCKING', 'CANCELLING'

NEEDS = {'goto': EMPTY, 'pick': EMPTY, 'drop': LOADED, 'charge': EMPTY}
AFTER = {'goto': EMPTY, 'pick': LOADED, 'drop': EMPTY, 'charge': EMPTY}

# load state after a dock_pallet goal that ended without success, by the step it stopped at
AFTER_FAILURE = {
    'pick': {'VALIDATING': EMPTY, 'NAVIGATING': EMPTY, 'DOCKING': EMPTY, 'CORRECTING': EMPTY,
             'INSERTING': UNKNOWN, 'LIFTING': UNKNOWN, 'CARRYING_OUT': UNKNOWN},
    'drop': {'VALIDATING': LOADED, 'NAVIGATING': LOADED, 'GATE': LOADED, 'DOCKING': LOADED,
             'LOWERING': UNKNOWN, 'EXITING': UNKNOWN, 'CHECKING': EMPTY},
}


@dataclass
class Task:
    type: str
    dock_id: str = ''
    pose: tuple = None          # goto only: (frame_id, x, y, qz, qw)


@dataclass
class Mission:
    id: str
    tasks: list
    state: str = QUEUED
    index: int = 0
    task_states: list = field(default_factory=list)

    def __post_init__(self):
        self.task_states = [PENDING] * len(self.tasks)


@dataclass
class Outcome:
    """How an action goal ended.

    kind: 'ok'; 'failed' (it ran and did not succeed; step says where); 'rejected' (never started, nothing
    moved); 'lost' (no result: nothing is known about the robot).
    """
    kind: str
    step: str = ''
    message: str = ''


def load_after(task_type, outcome, load):
    """Load state after a task ended with this outcome."""
    if outcome.kind == 'ok':
        return AFTER[task_type]
    if outcome.kind == 'rejected':
        return load
    if outcome.kind == 'lost':
        return UNKNOWN
    if task_type in AFTER_FAILURE:
        return AFTER_FAILURE[task_type].get(outcome.step, UNKNOWN)
    return load                 # goto and charge do not touch the forks


def sequence_problem(tasks, load):
    """Text if the tasks cannot run in this order starting with this load, else None."""
    for number, task in enumerate(tasks, 1):
        if NEEDS[task.type] != load:
            return f'task {number} ({task.type}) needs the forks {NEEDS[task.type]}, they would be {load}'
        load = AFTER[task.type]
    return None


def load_after_tasks(tasks, load):
    for task in tasks:
        load = AFTER[task.type]
    return load


def task_problem(task, charge_stations):
    """Text if one task is not usable, else None."""
    if task.type not in TASK_TYPES:
        return f'unknown task type {task.type!r} (known: {", ".join(TASK_TYPES)})'
    if task.type == 'goto':
        if task.pose is None or task.pose[0] != 'map':
            return 'goto needs a pose in the map frame'
        numbers = task.pose[1:]
        if not all(v == v and abs(v) < float('inf') for v in numbers):
            return 'goto pose holds a value that is not a number'
        if abs(numbers[2] ** 2 + numbers[3] ** 2 - 1.0) > 0.01:
            return 'goto pose orientation is not a unit quaternion about z'
        return None
    if not task.dock_id:
        return f'{task.type} needs a dock_id'
    if task.type == 'charge' and task.dock_id not in charge_stations:
        return f'{task.dock_id!r} is not a charge station of the task manager config'
    return None
