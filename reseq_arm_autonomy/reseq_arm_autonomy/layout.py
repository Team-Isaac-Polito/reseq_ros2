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
# The Touch panels are BELOW the rulebook rail height (the Inspect pipes stay on the 60 cm
# rail). Reason: the arm base is only 6 cm above the floor and the real beak tip (not the
# virtual 0.55 m point) cannot be brought level to a hole at 60 cm; IK scans show that at
# 60 cm only a 34 degree nose-up beak is reachable, and then the hole is not visible in the
# wrist camera. At this height a level beak reaches the hole from a spot 0.2 m closer.
TOUCH_HEIGHT = 0.40
WALL_HALF_WIDTH = 1.4

# Inspect: a short square pipe sticks out of the wall; the sign is at its bottom.
PIPE_LENGTH = 0.12
PIPE_INNER = 0.08
PIPE_WALL = 0.004
SIGN_SIZE = 0.07

# Touch: a panel on the rail with a square 20 mm hole. The beak is wider than the hole, so it
# touches the panel face at the hole (the real beak tip, see BEAK_TIP_IN_WRIST).
PANEL_SIZE = 0.20
PANEL_THICKNESS = 0.03
HOLE_DIAMETER = 0.02
HOLE_DEPTH = 0.03

# Two points in the arm_roll_wrist_link frame (x, y, z in metres). The camera sits at
# (0, -0.03, 0.15) in the same frame.
#
# TOOL_REFERENCE_IN_WRIST is the reference point of the move commands (translations and
# rotations are about it) and of the tip pose in the state the models see. It is the same for
# Inspect and Touch, because one model serves both tasks and its actions must mean the same
# thing. It is only a reference for the commands, not a body: 55 cm along the camera axis.
TOOL_REFERENCE_IN_WRIST = (0.0, -0.03, 0.55)
# BEAK_TIP_IN_WRIST is the physical front of the beak. Touch is scored and its expert goal is
# set with this point.
#
# Source of the beak point: beak_body.STL and beak_finger_upper.STL (with the
# finger joint origin 0.1307 m up the wrist z axis) both end at z = 0.2006 m; the front face
# spans x -0.021 to 0.021 and y 0.0162 to 0.0285, so its centre is (0, 0.0224).
BEAK_TIP_IN_WRIST = (0.0, 0.0224, 0.2006)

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
        face = (WALL_X - PANEL_THICKNESS, y, TOUCH_HEIGHT)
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
