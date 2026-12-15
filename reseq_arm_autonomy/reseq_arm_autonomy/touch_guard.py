"""Touch contact guard: a model 'done' is only accepted after the beak touched the panel.

The guard uses no ground truth, only what the robot knows. Contact is a stalled arm: the
executor's progress watch sees the joints stop getting closer to their target (the signal
that otherwise ends a trial as arm_stuck). When the model says done without contact, the
driver creeps forward along the beak axis in small steps and asks again.

Off by default (--touch-guard in arm_eval) so raw model numbers stay comparable.
"""

import numpy as np

from .moves import Move

# One creep is 5 mm along the tool x axis (the beak axis); at most 8 creeps, 4 cm in total.
CREEP_STEP_M = 0.005
MAX_CREEPS = 8
# A stall in one of the first moves is not contact: the beak is still far from the panel (for
# example the arm is wedged from the previous trial). Real contact comes after about 10 steps.
MIN_STEPS_BEFORE_CONTACT = 3


class TouchGuard:
    """Counts the creeps of one trial and builds the creep move."""

    def __init__(self, creep_step_m=CREEP_STEP_M, max_creeps=MAX_CREEPS):
        self.creep_step_m = creep_step_m
        self.max_creeps = max_creeps
        self.creeps = 0

    def creep_move(self):
        """The next creep (a move forward along the beak axis), or None when used up."""
        if self.creeps >= self.max_creeps:
            return None
        self.creeps += 1
        return Move(translation=np.array([self.creep_step_m, 0.0, 0.0]))

    @staticmethod
    def is_contact(steps_done):
        """True when a stalled move counts as contact (enough steps were made first)."""
        return steps_done >= MIN_STEPS_BEFORE_CONTACT
