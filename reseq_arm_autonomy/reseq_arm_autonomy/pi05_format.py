"""Request and answer format of pi05_droid (openpi). No ROS.

pi05_droid was trained on a Franka arm. It reads 7 joint angles and answers 15 rows of
7 joint velocities plus a gripper value. Our arm has other joints, so we do not send our
joint angles. Instead:

- The state is a fixed "virtual Franka" posture (the DROID reset posture).
- The joint velocity rows are turned into an end-effector offset with the Jacobian of
  that posture (Franka kinematics, finite differences), then handled like LAP rows
  (offsets in the base frame, the DROID frame mapping of lap_format).

This is a choice we made to be able to try the model at all; the posture does not
follow our arm, and the camera looks along our tool, not down like in DROID.
"""

import math

import numpy as np

from . import lap_format
from .kinematics import rotation_vector

# DROID reset posture of the Franka (radians).
VIRTUAL_Q = np.array([0.0, -math.pi / 5.0, 0.0, -4.0 * math.pi / 5.0, 0.0, 0.6 * math.pi, 0.0])

# Franka Panda, modified DH rows (a_{i-1}, d_i, alpha_{i-1}).
PANDA_DH = (
    (0.0, 0.333, 0.0),
    (0.0, 0.0, -math.pi / 2.0),
    (0.0, 0.316, math.pi / 2.0),
    (0.0825, 0.0, math.pi / 2.0),
    (-0.0825, 0.384, -math.pi / 2.0),
    (0.0, 0.0, math.pi / 2.0),
    (0.088, 0.0, math.pi / 2.0),
)
# Flange 0.107 m, hand turned by -45 degrees, tool center point 0.1034 m further.
TCP_DISTANCE_M = 0.107 + 0.1034
HAND_TURN_RAD = -math.pi / 4.0

# DROID applies a joint velocity action as this many radians per control step (15 Hz).
RADIANS_PER_STEP = 0.2
JOINT_COUNT = 7
ROWS = 15


def dh_transform(a, d, alpha, theta):
    ca, sa = math.cos(alpha), math.sin(alpha)
    ct, st = math.cos(theta), math.sin(theta)
    return np.array([
        [ct, -st, 0.0, a],
        [st * ca, ct * ca, -sa, -d * sa],
        [st * sa, ct * sa, ca, d * ca],
        [0.0, 0.0, 0.0, 1.0]])


def panda_forward(q):
    """Pose of the tool center point in the Franka base frame (4x4)."""
    pose = np.eye(4)
    for (a, d, alpha), theta in zip(PANDA_DH, q, strict=True):
        pose = pose @ dh_transform(a, d, alpha, theta)
    hand = dh_transform(0.0, TCP_DISTANCE_M, 0.0, HAND_TURN_RAD)
    return pose @ hand


def panda_jacobian(q, step=1e-6):
    """6x7 Jacobian [linear; angular] in the base frame, by finite differences."""
    q = np.asarray(q, dtype=float)
    base = panda_forward(q)
    jacobian = np.zeros((6, JOINT_COUNT))
    for joint in range(JOINT_COUNT):
        moved = q.copy()
        moved[joint] += step
        pose = panda_forward(moved)
        jacobian[:3, joint] = (pose[:3, 3] - base[:3, 3]) / step
        turn = pose[:3, :3] @ base[:3, :3].T
        jacobian[3:, joint] = rotation_vector(turn) / step
    return jacobian


def build_request(image_rgb, prompt, q=VIRTUAL_Q):
    """The openpi DROID request. The wrist image goes into both camera slots."""
    image = lap_format.resize_with_pad(image_rgb)
    return {
        'observation/exterior_image_1_left': image,
        'observation/wrist_image_left': image,
        'observation/joint_position': np.asarray(q, dtype=np.float64),
        'observation/gripper_position': np.zeros(1, dtype=np.float64),
        'prompt': prompt,
    }


def actions_to_rows(actions, q=VIRTUAL_Q):
    """Joint velocity rows to cumulative end-effector rows [dx dy dz drx dry drz grip].

    Every row is the offset from the current pose after that many steps (as LAP rows).
    """
    actions = np.asarray(actions, dtype=float)
    if actions.ndim != 2 or actions.shape[0] < 1 or actions.shape[1] < JOINT_COUNT:
        raise ValueError(f'Unexpected pi05 actions shape {actions.shape}')
    if not np.all(np.isfinite(actions)):
        raise ValueError('pi05 actions are not finite')
    jacobian = panda_jacobian(q)
    velocity = np.clip(actions[:, :JOINT_COUNT], -1.0, 1.0)
    joint_steps = np.cumsum(velocity * RADIANS_PER_STEP, axis=0)
    rows = np.zeros((actions.shape[0], 7))
    rows[:, :6] = joint_steps @ jacobian.T
    if actions.shape[1] > JOINT_COUNT:
        rows[:, 6] = actions[:, JOINT_COUNT]
    return rows


def parse_response(response, tip_pose, rows_executed, q=VIRTUAL_Q):
    """A pi05 answer to one Move in the tool frame. A bad answer raises ValueError."""
    if 'actions' not in response:
        raise ValueError('pi05 answer has no actions')
    rows = actions_to_rows(response['actions'], q)
    return lap_format.parse_response({'actions': rows}, tip_pose, 'droid', rows_executed)
