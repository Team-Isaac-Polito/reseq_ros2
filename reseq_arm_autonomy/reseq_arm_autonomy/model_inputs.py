"""What the fine-tuned model sees and answers: state vector, request and response.

Used by the data converter (HPC), the SmolVLA policy server (HPC) and the robot side
client (policies.SmolvlaPolicy), so training and robot use the same numbers. No ROS.
"""

import base64
import math

import numpy as np

from .episodes import ACTION_DIM, JOINT_COUNT, encode_model_jpeg
from .moves import Move

# joints (6), tool tip position (3), tool tip rotation as two matrix columns (6).
STATE_DIM = JOINT_COUNT + 3 + 6
DONE_THRESHOLD = 0.5


def state_vector(q, tip_pose):
    """The robot state for the model, from the joint angles and the 4x4 tip pose."""
    pose = np.asarray(tip_pose, dtype=float)
    rotation = pose[:3, :3]
    return np.concatenate([
        np.asarray(q, dtype=float), pose[:3, 3], rotation[:, 0], rotation[:, 1]])


def build_request(image, tip_pose, q, instruction):
    """JSON body for the policy server: model JPEG (base64), state and task sentence."""
    jpeg = encode_model_jpeg(image)
    return {
        'image': base64.b64encode(jpeg).decode(),
        'state': [float(v) for v in state_vector(q, tip_pose)],
        'task': instruction,
    }


def parse_response(response, done_threshold=DONE_THRESHOLD):
    """The Move in a server answer. Raises ValueError for a malformed or non finite answer."""
    action = response.get('action')
    if not isinstance(action, list) or len(action) != ACTION_DIM:
        raise ValueError(f'action must be a list of {ACTION_DIM} numbers')
    for value in action:
        if isinstance(value, bool) or not math.isfinite(float(value)):
            raise ValueError('action holds a value that is not a finite number')
    values = np.array(action, dtype=float)
    return Move(translation=values[:3], rotation=values[3:6],
                done=bool(values[6] > done_threshold))
