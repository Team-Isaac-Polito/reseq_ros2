"""Safety limits for arm moves. Pure numpy, no ROS."""

import numpy as np


class Workspace:
    """An axis aligned box in arm_base_link that the tool tip may not leave."""

    def __init__(self, low, high):
        self.low = np.array(low, dtype=float)
        self.high = np.array(high, dtype=float)

    def contains(self, point):
        inside_low = bool(np.all(np.asarray(point) >= self.low - 1e-9))
        inside_high = bool(np.all(np.asarray(point) <= self.high + 1e-9))
        return inside_low and inside_high

    def clamp(self, point):
        return np.minimum(np.maximum(np.asarray(point), self.low), self.high)


def joints_inside(q, lower, upper, margin):
    """True when every joint is at least margin radians inside its limits."""
    q = np.asarray(q)
    above = np.all(q >= np.asarray(lower) + margin)
    below = np.all(q <= np.asarray(upper) - margin)
    return bool(above and below)


def largest_joint_jump(q_from, q_to):
    return float(np.max(np.abs(np.asarray(q_to) - np.asarray(q_from))))


def too_old(received_at, now, max_age_s):
    """True when nothing was received yet, or the last message is older than max_age_s."""
    if received_at is None:
        return True
    return (now - received_at) > max_age_s


def limit_joint_velocity(velocity, max_speed, joint_limits):
    """Clip each joint velocity to min(max_speed, the joint's own speed limit)."""
    cap = np.minimum(max_speed, np.asarray(joint_limits))
    return np.clip(velocity, -cap, cap)
