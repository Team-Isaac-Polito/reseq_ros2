"""Turn end-effector moves into joint targets and joint velocities. No ROS.

Plan: the move is clipped, the target pose must stay in the workspace box, an IK step
from the current joints gives the joint target, and the joint limits and the size of
the joint jump are checked. Servo: a proportional law with a speed cap.
"""

from dataclasses import dataclass

import numpy as np

from . import kinematics
from .limits import Workspace, joints_inside, largest_joint_jump, limit_joint_velocity
from .moves import Move, apply_move, clip_move, is_finite_move


def scaled_move(move, factor):
    return Move(move.translation * factor, move.rotation * factor, move.done)


@dataclass
class Plan:
    ok: bool
    reason: str = ''
    q_target: np.ndarray = None
    target_pose: np.ndarray = None
    clipped: bool = False


class MovePlanner:
    def __init__(self, arm, cfg):
        self.arm = arm
        self.cfg = cfg
        self.workspace = Workspace(cfg['workspace_low'], cfg['workspace_high'])

    def plan(self, q, move):
        """Joint target for a move from joints q, or a rejection with the reason."""
        if not is_finite_move(move):
            return Plan(False, 'move_not_finite')
        clipped_move = clip_move(
            move, self.cfg['max_step_translation_m'], self.cfg['max_step_rotation_rad'])
        clipped = not (
            np.allclose(clipped_move.translation, move.translation)
            and np.allclose(clipped_move.rotation, move.rotation))
        first = None
        # A step the arm cannot make near a singular posture often works at half its size.
        for factor in self.cfg['step_shrink_factors']:
            plan = self.plan_step(q, scaled_move(clipped_move, factor), clipped or factor < 1.0)
            if plan.ok:
                return plan
            first = first or plan
        return first

    def plan_step(self, q, step, clipped):
        current = self.arm.forward(q)
        target = apply_move(current, step)
        if not self.workspace.contains(target[:3, 3]):
            return Plan(False, 'outside_workspace', clipped=clipped)
        return self.solve(q, target, clipped, self.tolerance_for(step))

    def tolerance_for(self, move):
        """A step may fall short by a fraction of its size, but never by more than that."""
        fraction = self.cfg['ik_residual_fraction']
        translation = float(np.linalg.norm(move.translation))
        rotation = float(np.linalg.norm(move.rotation))
        return (max(self.cfg['ik_tolerance_m'], fraction * translation),
                max(self.cfg['ik_tolerance_rad'], fraction * rotation))

    def solve(self, q, target, clipped=False, tolerance=None):
        if tolerance is None:
            tolerance = (self.cfg['ik_tolerance_m'], self.cfg['ik_tolerance_rad'])
        # Near a singular posture the first damping is too sluggish; try a lighter one.
        for damping in self.cfg['ik_dampings']:
            q_target, reached = kinematics.solve_ik(
                self.arm, target, q, damping=damping,
                iterations=self.cfg['ik_iterations'], tolerance=tolerance)
            if reached:
                break
        if not reached:
            return Plan(False, 'ik_failed', clipped=clipped)
        margin = self.cfg['joint_margin_rad']
        if not joints_inside(q_target, self.arm.lower, self.arm.upper, margin):
            return Plan(False, 'joint_limit', clipped=clipped)
        if largest_joint_jump(q, q_target) > self.cfg['max_joint_jump_rad']:
            return Plan(False, 'joint_jump', clipped=clipped)
        return Plan(True, '', q_target, target, clipped)


class JointServo:
    """Velocity command that drives joints to a target and says when it is there."""

    def __init__(self, arm, cfg):
        self.arm = arm
        self.cfg = cfg

    def velocity(self, q, q_target):
        error = np.asarray(q_target) - np.asarray(q)
        velocity = self.cfg['servo_gain'] * error
        return limit_joint_velocity(
            velocity, self.cfg['max_joint_speed'], self.arm.max_velocity * 0.5)

    def reached(self, q, q_target):
        error = np.abs(np.asarray(q_target) - np.asarray(q))
        return bool(np.max(error) <= self.cfg['joint_tolerance_rad'])


class ProgressWatch:
    """Detects a servo that no longer gets closer to its target."""

    def __init__(self, stuck_timeout_s, min_gain_rad=0.005):
        self.stuck_timeout_s = stuck_timeout_s
        self.min_gain_rad = min_gain_rad
        self.best_error = None
        self.best_time = None

    def update(self, error, now):
        """Feed the current largest joint error. Returns True when stuck."""
        if self.best_error is None or error < self.best_error - self.min_gain_rad:
            self.best_error = error
            self.best_time = now
            return False
        return (now - self.best_time) > self.stuck_timeout_s
