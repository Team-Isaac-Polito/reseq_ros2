"""The trial start waits for the robot body to stop moving after the teleport."""

import inspect

import numpy as np
import pytest

# evaluate needs rclpy (run these tests with ROS sourced).
pytest.importorskip('rclpy')

from reseq_arm_autonomy import evaluate


class FakeTruth:
    """Base height that rises 1 mm per call until it reaches 12 mm, then stays."""

    def __init__(self):
        self.calls = 0

    def arm_base_pose(self):
        self.calls += 1
        pose = np.eye(4)
        pose[2, 3] = min(self.calls, 12) * 0.001
        return pose


def test_wait_base_settled_returns_only_after_the_height_stops_changing(monkeypatch):
    monkeypatch.setattr(evaluate.time, 'sleep', lambda seconds: None)
    truth = FakeTruth()
    evaluate.wait_base_settled(truth)
    # 12 calls to reach the final height, then a full window of constant readings.
    window = int(evaluate.BASE_SETTLE_WINDOW_S / evaluate.POLL_PERIOD_S)
    assert truth.calls >= 12 + window - 1


def test_run_trial_waits_for_the_base_before_it_computes_the_goal():
    source = inspect.getsource(evaluate.run_trial)
    assert source.index('wait_base_settled(truth)') < source.index('goal_base_pose(')
