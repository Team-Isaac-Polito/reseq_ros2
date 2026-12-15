"""Where the dexterity targets are. Shared by the world generator and the evaluator.

The exact sizes of the league's apparatus are not in the extracted rulebook text.
Every size below is an assumption chosen to be plausible; change it here only.

World frame: +X points from the robot start toward the wall, +Y is left, +Z is up.
The robot base_link origin starts near x = 0 facing +X.
"""

import math

import numpy as np

# Wall and rail
WALL_X = 0.68  # front face of the wall; chosen so the arm can reach it (see README)
RAIL_HEIGHT = 0.60  # rulebook: linear rails are mounted at 60 cm
WALL_HALF_WIDTH = 1.4

# Inspect: a short square pipe sticks out of the wall; the sign is at its bottom.
PIPE_LENGTH = 0.12
PIPE_INNER = 0.08
PIPE_WALL = 0.004
SIGN_SIZE = 0.07

# Touch: a panel on the rail with a round hole for the 6 mm tool shaft.
PANEL_SIZE = 0.20
PANEL_THICKNESS = 0.03
HOLE_DIAMETER = 0.02
HOLE_DEPTH = 0.03

# The tool tip is a virtual point 55 cm along the camera axis (the camera is 3 cm off the
# wrist axis), as if a long shaft were held in the beak. It is the end effector for the
# models. It is not a physical body.
TOOL_TIP_IN_WRIST = (0.0, -0.03, 0.55)

# Slots along the rail (world y). Inspect and touch targets alternate.
INSPECT_Y = (-0.9, -0.3, 0.3, 0.9)
TOUCH_Y = (-0.6, 0.0, 0.6)
INSPECT_SIGNS = ('A', 'E', 'K', 'R')


class Target:
    """A target in the world. Axis points out of the wall toward the robot."""

    def __init__(self, name, kind, position, axis, sign=''):
        self.name = name
        self.kind = kind
        # Opening of the pipe, or the front face of the hole.
        self.position = np.array(position, dtype=float)
        self.axis = np.array(axis, dtype=float)
        self.sign = sign


def inspect_targets():
    targets = []
    for index, y in enumerate(INSPECT_Y):
        opening = (WALL_X - PIPE_LENGTH, y, RAIL_HEIGHT)
        targets.append(Target(f'inspect_{index}', 'inspect', opening, (-1, 0, 0),
                              INSPECT_SIGNS[index]))
    return targets


def touch_targets():
    targets = []
    for index, y in enumerate(TOUCH_Y):
        face = (WALL_X - PANEL_THICKNESS, y, RAIL_HEIGHT)
        targets.append(Target(f'touch_{index}', 'touch', face, (-1, 0, 0)))
    return targets


def all_targets():
    return inspect_targets() + touch_targets()


def find_target(name):
    for target in all_targets():
        if target.name == name:
            return target
    raise ValueError(f'Unknown target {name}')


def sign_center(target):
    """Center of the sign at the bottom of an inspect pipe."""
    return target.position - target.axis * (PIPE_LENGTH - 0.002)


def hole_bottom(target):
    return target.position - target.axis * HOLE_DEPTH


def yaw_of_axis(axis):
    return math.atan2(axis[1], axis[0])


# base_link (the Gazebo model origin) to arm_base_link, from the URDF (body_to_arm_joint
# and chassis1_joint).
ARM_BASE_IN_BASE_LINK = (0.10295, 0.0, 0.0609)
