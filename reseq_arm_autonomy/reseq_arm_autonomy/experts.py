"""Baseline policies that need no model: still, random and a scripted expert."""

import numpy as np

from .moves import Move, relative_move

EXPERT_TRANSLATION_TOLERANCE_M = 0.01
EXPERT_ROTATION_TOLERANCE_RAD = 0.06


def still_move():
    """The policy that never moves. It must score 0 on every task."""
    return Move()


def random_move(rng, translation_m, rotation_rad):
    """A move of the full allowed size in a random direction (the bar a model must beat)."""
    return Move(
        translation=random_direction(rng) * translation_m,
        rotation=random_direction(rng) * rotation_rad)


def random_direction(rng):
    vector = rng.normal(size=3)
    return vector / np.linalg.norm(vector)


def expert_move(current_tip, goal_tip):
    """The move toward the true goal pose; done when the tip is close to it.

    It asks for the whole difference. The planner clips the size of the step.
    """
    move = relative_move(current_tip, goal_tip)
    near = float(np.linalg.norm(move.translation)) <= EXPERT_TRANSLATION_TOLERANCE_M
    aligned = float(np.linalg.norm(move.rotation)) <= EXPERT_ROTATION_TOLERANCE_RAD
    if near and aligned:
        return Move(done=True)
    return move
