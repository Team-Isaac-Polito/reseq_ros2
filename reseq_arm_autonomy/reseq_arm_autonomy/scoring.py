"""Scores one trial from a stream of true poses. Pure numpy, no ROS.

Success is sustained and at the end: the success region must hold, without a break, for
HOLD_S sim seconds up to the last sample. Passing through the region on the way does not
count. Two extra labelled fields keep the weaker facts: ever_inside (one single sample)
and ever_held (held for HOLD_S at some time, even if the trial ended elsewhere).
"""

import numpy as np

from . import geometry

# The success region must hold this long (sim seconds) up to the end of the trial.
HOLD_S = 2.0


class TrialScorer:
    """Feed it true camera and tip poses; it tracks success, the best values and the end."""

    def __init__(self, task, target):
        self.task = task
        self.target = target
        self.first = None
        self.last = None
        self.best_distance = None
        self.best_angle = None
        self.hold_start = None
        self.last_time = None
        self.ever_held = False
        self.ever_inside = False

    def metrics(self, camera_pose, tip_pose):
        if self.task == 'inspect':
            return geometry.inspect_success(camera_pose, self.target)
        return geometry.touch_success(tip_pose[:3, 3], self.target)

    def add(self, camera_pose, tip_pose, sim_time):
        inside, metrics = self.metrics(camera_pose, tip_pose)
        if self.first is None:
            self.first = metrics
        self.last = metrics
        self.last_time = sim_time
        self.best_distance = smaller(self.best_distance, metrics['distance_m'])
        if 'angle_rad' in metrics:
            self.best_angle = smaller(self.best_angle, metrics['angle_rad'])
        if inside:
            self.ever_inside = True
            if self.hold_start is None:
                self.hold_start = sim_time
            if sim_time - self.hold_start >= HOLD_S:
                self.ever_held = True
        else:
            self.hold_start = None
        return inside

    @property
    def sustained(self):
        """True when the success region has held for HOLD_S up to the last sample."""
        if self.hold_start is None or self.last_time is None:
            return False
        return self.last_time - self.hold_start >= HOLD_S

    def progress_values(self):
        """Start and end distance, and for Inspect the start and end angle."""
        if self.first is None:
            return {}
        values = {
            'start_distance_m': self.first['distance_m'],
            'end_distance_m': self.last['distance_m'],
            'best_distance_m': self.best_distance,
        }
        if self.task == 'inspect':
            values['start_angle_rad'] = self.first['angle_rad']
            values['end_angle_rad'] = self.last['angle_rad']
            values['best_angle_rad'] = self.best_angle
        return values


def smaller(current, value):
    if current is None or value < current:
        return value
    return current


def jsonable(value):
    """Convert numpy values and tuples inside metrics to plain JSON types."""
    if isinstance(value, dict):
        return {key: jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(item) for item in value]
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value
