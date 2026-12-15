"""An end-effector move and how to apply it. Pure numpy, no ROS.

The end effector (EEF) frame has +X along the tool and camera view, +Y to the left,
+Z up, when the arm is held level. Moves are small steps in that frame.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from .kinematics import rotation_about_axis, rotation_vector, transform_from


@dataclass
class Move:
    """Translation in metres and a rotation vector in radians, in the EEF frame."""

    translation: np.ndarray = field(default_factory=lambda: np.zeros(3))
    rotation: np.ndarray = field(default_factory=lambda: np.zeros(3))
    done: bool = False

    def is_zero(self):
        return float(np.linalg.norm(self.translation)) == 0.0 and float(
            np.linalg.norm(self.rotation)) == 0.0


def rotation_from_vector(vector):
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3)
    return rotation_about_axis(np.asarray(vector) / angle, angle)


def apply_move(pose, move):
    """Return the pose reached by doing the move from pose (both in arm_base_link)."""
    rotation = pose[:3, :3]
    position = pose[:3, 3] + rotation @ np.asarray(move.translation)
    new_rotation = rotation @ rotation_from_vector(move.rotation)
    return transform_from(new_rotation, position)


def relative_move(current, target):
    """The move that takes current to target, expressed in the current EEF frame."""
    rotation = current[:3, :3]
    translation = rotation.T @ (target[:3, 3] - current[:3, 3])
    delta = rotation.T @ target[:3, :3]
    return Move(translation=translation, rotation=rotation_vector(delta))


def clip_move(move, max_translation_m, max_rotation_rad):
    """Scale translation and rotation down, each on its own, to the given sizes."""
    translation = np.array(move.translation, dtype=float)
    rotation = np.array(move.rotation, dtype=float)
    length = float(np.linalg.norm(translation))
    if length > max_translation_m:
        translation = translation * (max_translation_m / length)
    angle = float(np.linalg.norm(rotation))
    if angle > max_rotation_rad:
        rotation = rotation * (max_rotation_rad / angle)
    return Move(translation=translation, rotation=rotation, done=move.done)


def is_finite_move(move):
    values = list(move.translation) + list(move.rotation)
    for value in values:
        if not math.isfinite(float(value)):
            return False
    return True
