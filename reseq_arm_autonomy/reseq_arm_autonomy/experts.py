"""Baseline policies that need no model: still, random and a scripted expert."""

import numpy as np

from .moves import Move, relative_move

# Done tolerances of the expert: (translation in metres, rotation in radians).
EXPERT_TOLERANCE = (0.01, 0.06)
# Touch is scored at the beak, 0.35 m before the reference point of the commands, so the
# Touch expert measures its translation error at the beak (see expert_move). It is done when
# the beak is within 6.5 mm in the panel plane (the success limit is 10 mm; the alignment
# before the push is much tighter, and a pressed beak cannot be moved sideways anyway) and
# within TOUCH_NORMAL_TOLERANCE_M along the tool axis (the panel stops the beak there, so that error cannot be driven to zero).
TOUCH_EXPERT_TOLERANCE = (0.0065, 0.05)
TOUCH_NORMAL_TOLERANCE_M = 0.003
# Touch is done in two phases so that the precise part happens while the hole is in the wrist
# camera's view (it leaves the view about 3 cm before contact): first the beak goes to a
# standoff in front of the hole and corrects its sideways error there; then it goes straight
# in (only the few millimetres of sideways drift are corrected on the way, no diagonal path).
ALIGN_STANDOFF_M = 0.10
ALIGN_BAND_M = 0.02
ALIGN_TOLERANCE_M = 0.002
# A recovery push is at least this fraction of the largest allowed step.
PERTURB_MIN_FRACTION = 0.4


def still_move():
    """The policy that never moves. It must score 0 on every task."""
    return Move()


def random_move(rng, translation_m, rotation_rad):
    """A move of the full allowed size in a random direction (the bar a model must beat)."""
    return Move(
        translation=random_direction(rng) * translation_m,
        rotation=random_direction(rng) * rotation_rad)


def perturbation_move(rng, translation_m, rotation_rad):
    """A random push for recovery data: 40 to 100 percent of the largest allowed step."""
    scale = float(rng.uniform(PERTURB_MIN_FRACTION, 1.0))
    return Move(
        translation=random_direction(rng) * translation_m * scale,
        rotation=random_direction(rng) * rotation_rad * scale)


def random_direction(rng):
    vector = rng.normal(size=3)
    return vector / np.linalg.norm(vector)


def align_push_goal(current_tip, goal_tip, beak_in_tip):
    """The reference-point pose to aim at this step for Touch (align at the standoff, then push).

    The goal is the true goal tip pose; the beak is where the precision matters, so the
    phases are decided on the beak. The hole axis is the goal beak's forward axis.
    """
    current = current_tip @ beak_in_tip
    goal = goal_tip @ beak_in_tip
    axis = goal[:3, 0]
    error = goal[:3, 3] - current[:3, 3]
    remaining = float(error @ axis)
    sideways = error - remaining * axis
    side = float(np.linalg.norm(sideways))
    at_standoff = remaining >= ALIGN_STANDOFF_M - ALIGN_BAND_M
    if remaining > ALIGN_STANDOFF_M + ALIGN_BAND_M:
        wanted = error - axis * ALIGN_STANDOFF_M
    elif at_standoff and side > ALIGN_TOLERANCE_M:
        wanted = sideways
    else:
        wanted = remaining * axis + sideways
    aim = goal.copy()
    aim[:3, 3] = current[:3, 3] + wanted
    return aim @ np.linalg.inv(beak_in_tip)


def expert_move(current_tip, goal_tip, tolerance=EXPERT_TOLERANCE, beak_in_tip=None):
    """The move toward the true goal pose; done when the tip is close to it.

    It asks for the whole difference. The planner clips the size of the step. With
    beak_in_tip (4x4, the beak seen from the reference point) the done check looks at the
    beak instead of the reference point: sideways error strict, error along the tool loose.
    """
    move = relative_move(current_tip, goal_tip)
    distance = float(np.linalg.norm(move.translation))
    if beak_in_tip is not None:
        move = relative_move(current_tip, align_push_goal(current_tip, goal_tip, beak_in_tip))
        beak_move = relative_move(current_tip @ beak_in_tip, goal_tip @ beak_in_tip)
        # Along the tool axis the panel stops the beak; only the sideways error is strict.
        distance = float(np.linalg.norm(beak_move.translation[1:]))
        if abs(beak_move.translation[0]) > TOUCH_NORMAL_TOLERANCE_M:
            distance = np.inf
    near = distance <= tolerance[0]
    aligned = float(np.linalg.norm(move.rotation)) <= tolerance[1]
    if near and aligned:
        return Move(done=True)
    return move
