"""Trial planning and result summaries for arm_eval. Pure numpy, no ROS."""

import math
from dataclasses import dataclass, field

import numpy as np

from . import geometry, kinematics, layout

# Random spawn offsets (the task statement): 5 cm and 8 degrees. The x offset is limited
# to 4 cm because the arm only just reaches the 60 cm rail (see the README).
SPAWN_X_M = 0.04
SPAWN_Y_M = 0.05
SPAWN_YAW_RAD = math.radians(8.0)

# A natural raised posture with the camera level in front of the arm (found with IK).
NOMINAL_RAISED_Q = (1.3, 0.0, 2.2, 0.0, 0.95, 0.0)

# Offsets of the "approach" start: the camera begins near the pipe or hole, as if an
# operator had driven the arm roughly into place. Each offset has a minimum size, so the
# start is outside the success region and the still policy cannot succeed by luck.
# Inspect: the camera starts lower than the rail height, because the arm cannot hold the
# camera level at 60 cm much farther than 0.35 m from the wall (see the README).
APPROACH_STANDOFF_M = (0.45, 0.55)
APPROACH_LATERAL_M = (0.0, 0.06)
APPROACH_DROP_M = (0.06, 0.12)
APPROACH_YAW_RAD = (0.28, 0.42)
APPROACH_PITCH_RAD = (0.0, 0.15)
# Touch: the tip starts in front of the hole, to the side, and turned.
TOUCH_APPROACH_M = 0.10
TOUCH_LATERAL_M = (0.05, 0.08)
TOUCH_VERTICAL_M = (0.02, 0.04)
TOUCH_YAW_RAD = (0.15, 0.25)
TOUCH_PITCH_RAD = (0.03, 0.10)

# A start must be clearly outside the success region, with a margin on each condition.
# Inspect: angle twice the threshold, sign 1.5 times as far from the image center as
# allowed, distance 1.1 times the threshold. Only 1.1 and not 1.5, because a camera 0.6 m
# from the pipe at rail height is out of the reach of the arm.
START_MIN_ANGLE_RAD = 2.0 * geometry.INSPECT_MAX_ANGLE_RAD
START_MIN_DISTANCE_M = 0.45
START_MIN_OFFSET = 1.5 * geometry.INSPECT_CENTER_FRACTION
# Touch: the tip is at least this far from the hole, and this far from its axis.
TOUCH_START_MIN_DISTANCE_M = 0.10
TOUCH_START_MIN_RADIAL_M = 0.04


@dataclass
class Trial:
    index: int
    task: str
    target: str
    robot_x: float
    robot_y: float
    robot_yaw: float
    start_mode: str
    seed: int
    notes: dict = field(default_factory=dict)


def make_trials(task, count, seed, start_mode):
    """Random trials: which target, and where the robot stands in front of it."""
    rng = np.random.default_rng(seed)
    if task == 'inspect':
        targets = layout.inspect_targets()
    else:
        targets = layout.touch_targets()
    trials = []
    for index in range(count):
        target = targets[int(rng.integers(len(targets)))]
        trials.append(Trial(
            index=index, task=task, target=target.name,
            robot_x=float(rng.uniform(-SPAWN_X_M, SPAWN_X_M)),
            robot_y=float(target.position[1] + rng.uniform(-SPAWN_Y_M, SPAWN_Y_M)),
            robot_yaw=float(rng.uniform(-SPAWN_YAW_RAD, SPAWN_YAW_RAD)),
            start_mode=start_mode, seed=int(rng.integers(1_000_000))))
    return trials


# Inspect standoff of the scripted expert: the camera stays within the arm's level reach.
EXPERT_STANDOFF_M = 0.30


def goal_tip_in_world(task, target, arm_model):
    """The tip pose that solves the task, used only by the scripted expert."""
    if task == 'inspect':
        camera = geometry.inspect_goal_pose(target, EXPERT_STANDOFF_M)
        return arm_model.tip_pose_from_camera(camera)
    return geometry.touch_goal_tip_pose(target)


def signed_uniform(rng, low_high):
    """A random value with magnitude in (low, high) and a random sign."""
    value = float(rng.uniform(*low_high))
    if rng.random() < 0.5:
        return -value
    return value


def approach_tip_pose(task, target, rng, arm_model):
    """A randomized start pose of the tool tip for the approach start, in the world frame.

    Inspect is offset and turned about the camera (the sign then leaves the image center);
    Touch is offset and turned about the tip.
    """
    if task == 'inspect':
        standoff = float(rng.uniform(*APPROACH_STANDOFF_M))
        base = geometry.inspect_goal_pose(target, standoff)
        offset = np.array([
            0.0, signed_uniform(rng, APPROACH_LATERAL_M), -float(rng.uniform(*APPROACH_DROP_M))])
        yaw = signed_uniform(rng, APPROACH_YAW_RAD)
        pitch = signed_uniform(rng, APPROACH_PITCH_RAD)
    else:
        base = geometry.touch_goal_tip_pose(target, depth_m=-TOUCH_APPROACH_M)
        offset = np.array([
            0.0, signed_uniform(rng, TOUCH_LATERAL_M), signed_uniform(rng, TOUCH_VERTICAL_M)])
        yaw = signed_uniform(rng, TOUCH_YAW_RAD)
        pitch = signed_uniform(rng, TOUCH_PITCH_RAD)
    shifted = base.copy()
    shifted[:3, 3] = base[:3, 3] + base[:3, :3] @ offset
    shifted[:3, :3] = base[:3, :3] @ kinematics.rotation_from_rpy(0.0, pitch, yaw)
    if task == 'inspect':
        return arm_model.tip_pose_from_camera(shifted)
    return shifted


def start_is_success(task, target, tip_world, arm_model):
    """True when a start pose already solves the task (it must not)."""
    camera = arm_model.camera_pose_from_tip(tip_world)
    if task == 'inspect':
        ok, _ = geometry.inspect_success(camera, target)
    else:
        ok, _ = geometry.touch_success(tip_world[:3, 3], target)
    return ok


def start_margins(task, target, tip_world, arm_model):
    """The numbers that the start-margin rule looks at (logged for every trial)."""
    camera = arm_model.camera_pose_from_tip(tip_world)
    if task == 'inspect':
        metrics = geometry.inspect_metrics(camera, target)
        uv = metrics['sign_uv']
        offset = None if uv is None else max(abs(uv[0]), abs(uv[1]))
        return {'distance_m': metrics['distance_m'], 'angle_rad': metrics['angle_rad'],
                'sign_offset': offset}
    metrics = geometry.touch_metrics(tip_world[:3, 3], target)
    return {'distance_m': metrics['distance_m'], 'radial_m': metrics['radial_m'],
            'depth_m': metrics['depth_m']}


def start_has_margin(task, margins):
    """True when the start is clearly outside the success region on every condition."""
    if task == 'inspect':
        offset = margins['sign_offset']
        far_from_center = offset is None or offset >= START_MIN_OFFSET
        return bool(
            margins['angle_rad'] >= START_MIN_ANGLE_RAD
            and margins['distance_m'] >= START_MIN_DISTANCE_M
            and far_from_center)
    return bool(
        margins['distance_m'] >= TOUCH_START_MIN_DISTANCE_M
        and margins['radial_m'] >= TOUCH_START_MIN_RADIAL_M)


def summarize(results):
    """Counts and means over finished trial results (dictionaries)."""
    total = len(results)
    if total == 0:
        return {'trials': 0}
    successes = 0
    for result in results:
        if result['success']:
            successes += 1
    ever_held = sum(1 for result in results if result.get('ever_held'))
    return {
        'trials': total,
        'successes': successes,
        'ever_held_successes': ever_held,
        'success_rate': round(successes / total, 3),
        'mean_progress_distance': mean_of(results, 'progress_distance'),
        'mean_progress_angle': mean_of(results, 'progress_angle'),
        'mean_steps': mean_of(results, 'steps'),
        'mean_model_latency_s': mean_of(results, 'mean_model_latency_s'),
        'end_reasons': count_by(results, 'end_reason'),
    }


def mean_of(results, key):
    values = []
    for result in results:
        value = result.get(key)
        if value is not None:
            values.append(value)
    if not values:
        return None
    return round(sum(values) / len(values), 4)


def count_by(results, key):
    counts = {}
    for result in results:
        name = result.get(key)
        counts[name] = counts.get(name, 0) + 1
    return counts


def progress(start, end):
    """Fraction of the starting error that is gone (1 is perfect, negative is worse)."""
    if start is None or end is None or start <= 1e-9:
        return None
    return round(1.0 - end / start, 4)
