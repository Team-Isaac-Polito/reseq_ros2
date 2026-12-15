"""Task lifetime and per-task bookkeeping, independent of ROS."""

import math
import time
import uuid
from dataclasses import dataclass, field

TERMINAL = {'done', 'max_steps', 'cancelled', 'timed_out', 'failed'}

MAX_TASK_TIMEOUT_S = 1800

# The same words go to every model.
INSTRUCTIONS = {
    'inspect': 'Look into the pipe in front of the robot and read the sign at its bottom',
    'touch': 'Touch the inside of the hole in front of the robot with the tool tip',
}


def finite(value, name):
    """Return value as a float, or raise if it is not a finite number."""
    if isinstance(value, bool):
        raise ValueError(f'{name} must be a finite number')  # noqa: TRY004
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f'{name} must be a finite number')
    return value


def new_task_id():
    return 'arm-' + uuid.uuid4().hex[:8]


@dataclass
class Stats:
    """Counters that the evaluator reads from a finished task."""

    steps: int = 0
    rejected_moves: int = 0
    consecutive_rejects: int = 0
    model_calls: int = 0
    model_latency_s: list = field(default_factory=list)
    clipped_moves: int = 0
    reject_reasons: dict = field(default_factory=dict)

    def view(self):
        latencies = self.model_latency_s
        mean_latency = None
        if latencies:
            mean_latency = round(sum(latencies) / len(latencies), 3)
        return {
            'steps': self.steps,
            'rejected_moves': self.rejected_moves,
            'model_calls': self.model_calls,
            'mean_model_latency_s': mean_latency,
            'max_model_latency_s': round(max(latencies), 3) if latencies else None,
            'clipped_moves': self.clipped_moves,
            'reject_reasons': dict(self.reject_reasons),
        }

    def add_step(self):
        self.steps += 1
        self.consecutive_rejects = 0

    def add_reject(self, reason=''):
        self.rejected_moves += 1
        self.reject_reasons[reason] = self.reject_reasons.get(reason, 0) + 1
        self.consecutive_rejects += 1


@dataclass
class Task:
    kind: str
    arguments: dict
    timeout_s: float
    created: float
    id: str = field(default_factory=new_task_id)
    status: str = 'running'
    reason: str = ''
    stats: Stats = field(default_factory=Stats)
    finished: float | None = None
    wall_started: float = field(default_factory=time.monotonic)

    def view(self, now):
        """Return the task as a JSON-friendly dict."""
        end = now
        if self.finished is not None:
            end = self.finished
        return {
            'task_id': self.id,
            'kind': self.kind,
            'status': self.status,
            'reason': self.reason,
            'elapsed_s': round(end - self.created, 3),
            'timeout_s': self.timeout_s,
            'stats': self.stats.view(),
            'arguments': self.arguments,
        }


class Tasks:
    """All tasks of this run. At most one is active at a time."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.items = {}
        self.active = None
        # Changes whenever a task starts or ends; late replies compare it.
        self.generation = 0

    def start(self, kind, arguments, timeout_s):
        timeout_s = finite(timeout_s, 'timeout_s')
        if timeout_s < 1 or timeout_s > MAX_TASK_TIMEOUT_S:
            raise ValueError(f'timeout_s must be between 1 and {MAX_TASK_TIMEOUT_S}')
        if self.active:
            raise ValueError('A task is running; cancel it before starting another')
        task = Task(kind, arguments, timeout_s, self.clock())
        self.items[task.id] = task
        self.active = task
        self.generation += 1
        return task

    def finish(self, status, reason=''):
        if status not in TERMINAL:
            raise ValueError('Invalid terminal status')
        task = self.active
        if task is None:
            return None
        task.status = status
        task.reason = reason
        task.finished = self.clock()
        self.active = None
        self.generation += 1
        return task

    def current(self, task_id, generation):
        """True if this task is still the active one and has not restarted."""
        if self.active is None:
            return False
        if self.active.id != task_id:
            return False
        return self.generation == generation

    def expired(self):
        if self.active is None:
            return False
        age = self.clock() - self.active.created
        return age > self.active.timeout_s
