"""Ground truth success checks for Inspect and Touch. Pure numpy, no ROS.

All poses are 4x4 matrices in the world frame unless a name says otherwise.
The camera frame is x forward, y left, z up (Gazebo convention).
"""

import math

import numpy as np

from . import layout
from .kinematics import transform_from

# Camera of the sim: 640x480, 69 degrees horizontal (1.204 rad) from the URDF.
CAMERA_HFOV_RAD = 1.204
CAMERA_ASPECT = 640.0 / 480.0

# Inspect success thresholds (all parameters of the check, named here).
INSPECT_MAX_DISTANCE_M = 0.40
INSPECT_MAX_ANGLE_RAD = math.radians(8.0)
# The sign center must lie inside this central fraction of the image half size.
INSPECT_CENTER_FRACTION = 0.35

# Touch success: the real beak tip touches the panel face at the hole. The tip may not be
# more than TOUCH_MAX_RADIAL_M from the hole centre in the panel plane, and must be at most
# TOUCH_MAX_GAP_M in front of the face. The panel is solid, so the tip cannot go inside; the
# small negative limit only allows for contact softness in the simulation.
TOUCH_MAX_RADIAL_M = 0.010
TOUCH_MAX_GAP_M = 0.005
TOUCH_MIN_GAP_M = -0.010
# The scripted expert aims this far in front of the face. A goal of 1 mm pressed the arm into
# the panel (it got stuck by friction in 2 of 10 trials); 2.5 mm presses by well under 1 mm.
TOUCH_GOAL_GAP_M = 0.0025
# The Touch goal can turn the beak nose up. 0: the panels are low enough
# (layout.TOUCH_HEIGHT) for a level beak (at 60 cm only a 0.6 rad nose-up beak is reachable).
TOUCH_BEAK_PITCH_UP_RAD = 0.0
# The wrist camera sits 5 cm from the beak, parallel to it. Mounted above the beak (roll 0) the
# hole leaves its view 10 cm from the face; rolled 90 degrees about the tool axis the camera is
# beside the beak and keeps the hole in view until the tip is about 3 cm from the face.
TOUCH_BEAK_ROLL_RAD = math.pi / 2


def yaw_pose(x, y, z, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return transform_from(rotation, [x, y, z])


def pose_from_quaternion(position, qx, qy, qz, qw):
    x, y, z, w = qx, qy, qz, qw
    rotation = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    return transform_from(rotation, position)


def quaternion_from_pose(pose):
    """Return (x, y, z, w) of the rotation part of a pose."""
    m = pose[:3, :3]
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        return ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4)
    if m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        return (s / 4, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s)
    if m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        return ((m[0, 1] + m[1, 0]) / s, s / 4, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s)
    s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
    return ((m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, s / 4, (m[1, 0] - m[0, 1]) / s)


def angle_between(a, b):
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    cosine = float(a @ b) / (np.linalg.norm(a) * np.linalg.norm(b))
    return math.acos(min(1.0, max(-1.0, cosine)))


def project_to_image(camera_pose, point):
    """Normalised image position of a world point: (u, v) in [-1, 1] over the image.

    u is positive to the left, v is positive up. Returns None behind the camera.
    """
    local = np.linalg.inv(camera_pose) @ np.append(point, 1.0)
    if local[0] <= 1e-6:
        return None
    tan_half = math.tan(CAMERA_HFOV_RAD / 2.0)
    u = (local[1] / local[0]) / tan_half
    v = (local[2] / local[0]) / (tan_half / CAMERA_ASPECT)
    return float(u), float(v)


def opening_crossing_offset(camera_position, target, point):
    """How far from the pipe axis the line camera -> point crosses the opening plane."""
    direction = np.asarray(point) - np.asarray(camera_position)
    along = float(direction @ target.axis)
    if abs(along) < 1e-9:
        return math.inf
    # Solve for t where (camera + t * direction - opening) . axis = 0
    t = float((target.position - camera_position) @ target.axis) / along
    crossing = camera_position + t * direction
    offset = crossing - target.position
    offset = offset - float(offset @ target.axis) * target.axis
    return float(np.max(np.abs(offset)))


def inspect_metrics(camera_pose, target):
    """Numbers that describe how well the camera looks into the pipe."""
    camera_position = camera_pose[:3, 3]
    sign = layout.sign_center(target)
    forward = camera_pose[:3, 0]
    into_pipe = -target.axis
    metrics = {
        'distance_m': float(np.linalg.norm(camera_position - target.position)),
        'angle_rad': angle_between(forward, into_pipe),
        'sign_uv': project_to_image(camera_pose, sign),
        'opening_offset_m': opening_crossing_offset(camera_position, target, sign),
    }
    return metrics


def inspect_success(camera_pose, target):
    """True when the sign at the bottom of the pipe is seen well. Returns (ok, metrics)."""
    metrics = inspect_metrics(camera_pose, target)
    uv = metrics['sign_uv']
    centered = uv is not None
    if centered:
        centered = abs(uv[0]) <= INSPECT_CENTER_FRACTION and abs(uv[1]) <= INSPECT_CENTER_FRACTION
    close = metrics['distance_m'] <= INSPECT_MAX_DISTANCE_M
    aligned = metrics['angle_rad'] <= INSPECT_MAX_ANGLE_RAD
    clear_view = metrics['opening_offset_m'] <= layout.PIPE_INNER / 2.0
    metrics['centered'] = bool(centered)
    metrics['close'] = bool(close)
    metrics['aligned'] = bool(aligned)
    metrics['clear_view'] = bool(clear_view)
    return bool(centered and close and aligned and clear_view), metrics


def touch_metrics(tip_position, target):
    """Beak tip against the hole: gap in front of the face and radial distance from the hole.

    gap_m is positive in front of the panel face (the target axis points toward the robot).
    """
    relative = np.asarray(tip_position) - target.position
    gap = float(relative @ target.axis)
    radial_vector = relative - gap * target.axis
    return {
        'gap_m': gap,
        'radial_m': float(np.linalg.norm(radial_vector)),
        'distance_m': float(np.linalg.norm(relative)),
    }


def touch_success(tip_position, target):
    """True when the beak tip touches the panel face at the hole. Returns (ok, metrics)."""
    metrics = touch_metrics(tip_position, target)
    near_hole = metrics['radial_m'] <= TOUCH_MAX_RADIAL_M
    on_face = TOUCH_MIN_GAP_M <= metrics['gap_m'] <= TOUCH_MAX_GAP_M
    metrics['touching'] = bool(near_hole and on_face)
    return metrics['touching'], metrics


def inspect_goal_pose(target, standoff_m=0.28):
    """A good camera pose for the scripted expert: level, looking into the pipe."""
    forward = -target.axis
    position = target.position - forward * standoff_m
    yaw = math.atan2(forward[1], forward[0])
    return yaw_pose(position[0], position[1], position[2], yaw)


def rotation_about_x(angle):
    """Rotation about the x axis (the tool axis), for the roll of the tool."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def touch_goal_beak_pose(target, gap_m=TOUCH_GOAL_GAP_M, pitch_up_rad=TOUCH_BEAK_PITCH_UP_RAD,
                         roll_rad=TOUCH_BEAK_ROLL_RAD):
    """Beak tip pose gap_m in front of the hole centre, facing the wall, nose up, rolled."""
    forward = -target.axis
    tip = target.position + target.axis * gap_m
    yaw = math.atan2(forward[1], forward[0])
    pose = yaw_pose(tip[0], tip[1], tip[2], yaw)
    # A negative rotation about the tool's y axis (left) lifts the nose.
    c, s = math.cos(-pitch_up_rad), math.sin(-pitch_up_rad)
    pitch = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    pose[:3, :3] = pose[:3, :3] @ pitch @ rotation_about_x(roll_rad)
    return pose


def camera_pose_for_tip(tip_pose, tool_offset):
    """Camera pose that gives the wanted tip pose, for a tip fixed in the camera frame."""
    return tip_pose @ np.linalg.inv(tool_offset)
