"""Test doubles and input builders shared by the reseq_ros2 tests."""

from __future__ import annotations

import copy
import os

import yaml
from ament_index_python.packages import get_package_share_directory

from reseq_interfaces.msg import Remote

# Remote.buttons layout, see reseq_ros2.scaler.ButtonEnum
S1, S2, S3, S4, S5, BGREEN, BBLACK, BRED, BWHITE, BBLUE = range(10)
SWITCHES = (S1, S2, S3, S4, S5)


def idle_buttons() -> list[bool]:
    """Remote at rest: switches up (False), momentary buttons released (True)."""
    return [False, False, False, False, False, True, True, True, True, True]


def buttons(down: tuple[int, ...] = (), pressed: tuple[int, ...] = ()) -> list[bool]:
    """Build a button array with the given switches down and buttons pressed."""
    state = idle_buttons()
    for s in down:
        assert s in SWITCHES, f'{s} is not a switch'
        state[s] = True
    for b in pressed:
        assert b not in SWITCHES, f'{b} is not a momentary button'
        state[b] = False
    return state


def remote(
    lx: float = 0.0,
    ly: float = 0.0,
    lz: float = 0.0,
    rx: float = 0.0,
    ry: float = 0.0,
    rz: float = 0.0,
    btns: list[bool] | None = None,
) -> Remote:
    msg = Remote()
    msg.left.x, msg.left.y, msg.left.z = float(lx), float(ly), float(lz)
    msg.right.x, msg.right.y, msg.right.z = float(rx), float(ry), float(rz)
    msg.buttons = idle_buttons() if btns is None else list(btns)
    return msg


def load_description_config(version: str, filename: str) -> dict:
    """Load a YAML file from reseq_description/config/<version>/."""
    path = os.path.join(
        get_package_share_directory('reseq_description'), 'config', version, filename
    )
    with open(path) as f:
        return yaml.safe_load(f)


class RecordingPublisher:
    """Stand-in for an rclpy Publisher that stores every published message."""

    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        # publish() serialises the message: snapshot it so later mutations are not seen
        self.msgs.append(copy.deepcopy(msg))

    @property
    def last(self):
        return self.msgs[-1] if self.msgs else None

    def clear(self):
        self.msgs.clear()


class RecordingClient:
    """Stand-in for an rclpy service Client that stores every request."""

    def __init__(self):
        self.requests = []

    def call_async(self, request):
        self.requests.append(request)

    def wait_for_service(self, timeout_sec=None):
        return True

    @property
    def last(self):
        return self.requests[-1] if self.requests else None

    def clear(self):
        self.requests.clear()


def spin_until(executor, predicate, timeout: float, every=None, period: float = 0.05) -> bool:
    """Spin until predicate() is true or the timeout expires.

    every, if given, is called each period (e.g. to stream /remote like the real remote).
    """
    import time

    deadline = time.monotonic() + timeout
    next_tick = 0.0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if every is not None and now >= next_tick:
            every()
            next_tick = now + period
        executor.spin_once(timeout_sec=0.01)
        if predicate():
            return True
    return predicate()


def spin_for(executor, duration: float, every=None, period: float = 0.05):
    """Spin for a bounded observation window (used to check that nothing happens)."""
    spin_until(executor, lambda: False, duration, every=every, period=period)
