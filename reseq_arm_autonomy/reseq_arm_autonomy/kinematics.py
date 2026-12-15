"""Forward kinematics, Jacobian and damped least squares steps for the Rese.Q arm.

Pure numpy, no ROS. The chain comes from the robot URDF text, so it follows the model.
Poses are 4x4 matrices in the arm_base_link frame (+X forward, +Y left, +Z up).
"""

import math
import xml.etree.ElementTree as ET

import numpy as np

ROOT_LINK = 'arm_base_link'
CAMERA_LINK = 'cameras_holder_link'
WRIST_LINK = 'arm_roll_wrist_link'


def rotation_from_rpy(roll, pitch, yaw):
    """URDF convention: fixed axes x, then y, then z."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def rotation_about_axis(axis, angle):
    """Rodrigues formula for a unit axis."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array([
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ])


def transform_from(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix


def rotation_vector(rotation):
    """Axis times angle of a rotation matrix."""
    cos_angle = (np.trace(rotation) - 1.0) / 2.0
    cos_angle = min(1.0, max(-1.0, cos_angle))
    angle = math.acos(cos_angle)
    if angle < 1e-9:
        return np.zeros(3)
    if math.pi - angle < 1e-6:
        # Near 180 degrees the antisymmetric part vanishes; use the symmetric part.
        symmetric = (rotation + np.eye(3)) / 2.0
        column = int(np.argmax(np.diag(symmetric)))
        axis = symmetric[:, column] / math.sqrt(symmetric[column, column])
        return axis * angle
    axis = np.array([
        rotation[2, 1] - rotation[1, 2],
        rotation[0, 2] - rotation[2, 0],
        rotation[1, 0] - rotation[0, 1],
    ]) / (2.0 * math.sin(angle))
    return axis * angle


class Joint:
    """One revolute joint, or a fixed link when the axis is None."""

    def __init__(self, name, origin, axis, lower, upper, velocity):
        self.name = name
        self.origin = origin
        self.axis = axis
        self.lower = lower
        self.upper = upper
        self.velocity = velocity


def floats(text, default):
    if text is None:
        return default
    return [float(value) for value in text.split()]


def read_joint(element):
    origin_element = element.find('origin')
    xyz = [0.0, 0.0, 0.0]
    rpy = [0.0, 0.0, 0.0]
    if origin_element is not None:
        xyz = floats(origin_element.get('xyz'), xyz)
        rpy = floats(origin_element.get('rpy'), rpy)
    origin = transform_from(rotation_from_rpy(*rpy), xyz)
    axis = None
    lower = -math.inf
    upper = math.inf
    velocity = math.inf
    if element.get('type') == 'revolute':
        axis_element = element.find('axis')
        axis = np.array(floats(axis_element.get('xyz'), [1.0, 0.0, 0.0]))
        axis = axis / np.linalg.norm(axis)
        limit = element.find('limit')
        lower = float(limit.get('lower'))
        upper = float(limit.get('upper'))
        velocity = float(limit.get('velocity'))
    return Joint(element.get('name'), origin, axis, lower, upper, velocity)


def chain_from_urdf(urdf_text, tip_link, root_link=ROOT_LINK):
    """Return the joints from root_link to tip_link, in order."""
    root = ET.fromstring(urdf_text)
    by_child = {}
    for element in root.findall('joint'):
        child = element.find('child').get('link')
        by_child[child] = element
    elements = []
    link = tip_link
    while link != root_link:
        if link not in by_child:
            raise ValueError(f'No chain from {root_link} to {tip_link}')
        element = by_child[link]
        elements.append(element)
        link = element.find('parent').get('link')
    elements.reverse()
    return [read_joint(element) for element in elements]


class ArmKinematics:
    """Kinematics of the revolute joints of a chain, with an optional fixed tool offset."""

    def __init__(self, joints, tool_offset=None):
        self.joints = joints
        self.active = []
        for joint in joints:
            if joint.axis is not None:
                self.active.append(joint)
        self.names = [joint.name for joint in self.active]
        self.lower = np.array([joint.lower for joint in self.active])
        self.upper = np.array([joint.upper for joint in self.active])
        self.max_velocity = np.array([joint.velocity for joint in self.active])
        if tool_offset is None:
            tool_offset = np.eye(4)
        self.tool_offset = tool_offset

    def forward(self, q):
        """Pose of the tool frame in the root frame for joint angles q (active joints)."""
        pose = np.eye(4)
        index = 0
        for joint in self.joints:
            pose = pose @ joint.origin
            if joint.axis is not None:
                rotation = rotation_about_axis(joint.axis, q[index])
                pose = pose @ transform_from(rotation, [0.0, 0.0, 0.0])
                index += 1
        return pose @ self.tool_offset

    def jacobian(self, q, step=1e-6):
        """6xN Jacobian [linear; angular] in the root frame, by finite differences."""
        base = self.forward(q)
        jacobian = np.zeros((6, len(q)))
        for i in range(len(q)):
            moved = np.array(q, dtype=float)
            moved[i] += step
            pose = self.forward(moved)
            jacobian[:3, i] = (pose[:3, 3] - base[:3, 3]) / step
            delta = pose[:3, :3] @ base[:3, :3].T
            jacobian[3:, i] = rotation_vector(delta) / step
        return jacobian

    def clamp(self, q, margin=0.0):
        return np.clip(q, self.lower + margin, self.upper - margin)


def pose_error(current, target):
    """6-vector from the current pose to the target pose, both in the root frame."""
    error = np.zeros(6)
    error[:3] = target[:3, 3] - current[:3, 3]
    delta = target[:3, :3] @ current[:3, :3].T
    error[3:] = rotation_vector(delta)
    return error


def damped_step(jacobian, error, damping, weights=None):
    """Joint change that reduces error: dq = J^T (J J^T + lambda^2 I)^-1 e."""
    if weights is not None:
        jacobian = jacobian * np.asarray(weights)[None, :]
    size = jacobian.shape[0]
    matrix = jacobian @ jacobian.T + (damping ** 2) * np.eye(size)
    dq = jacobian.T @ np.linalg.solve(matrix, error)
    if weights is not None:
        dq = dq * np.asarray(weights)
    return dq


def solve_ik(kinematics, target, q_start, damping=0.05, iterations=200, tolerance=(1e-3, 2e-3),
             orientation_weight=1.0):
    """Damped least squares to reach target from q_start. Returns (q, reached).

    tolerance is (position metres, rotation radians). Joint limits are enforced
    after every step, so the answer is always inside the limits.
    """
    q = np.array(q_start, dtype=float)
    scale = np.array([1.0, 1.0, 1.0, orientation_weight, orientation_weight, orientation_weight])
    for _ in range(iterations):
        current = kinematics.forward(q)
        error = pose_error(current, target) * scale
        if np.linalg.norm(error[:3]) < tolerance[0] and np.linalg.norm(error[3:]) < tolerance[1]:
            return q, True
        jacobian = kinematics.jacobian(q) * scale[:, None]
        dq = damped_step(jacobian, error, damping)
        biggest = float(np.max(np.abs(dq)))
        if biggest > 0.2:
            dq = dq * (0.2 / biggest)
        q = kinematics.clamp(q + dq)
    return q, False


def tool_offset_in_camera(camera_joint, tool_in_wrist):
    """Tool tip position in the camera frame, with the camera's orientation.

    The camera is fixed to the wrist link. The tool tip is a point given in the wrist
    frame. The result keeps the camera axes: x forward, y left, z up.
    """
    tip_in_wrist = np.array([tool_in_wrist[0], tool_in_wrist[1], tool_in_wrist[2], 1.0])
    tip_in_camera = np.linalg.inv(camera_joint.origin) @ tip_in_wrist
    return transform_from(np.eye(3), tip_in_camera[:3])


def solve_ik_multistart(kinematics, target, rng, prefer, tries=40, wanted=6,
                        tolerance=(1e-3, 2e-3)):
    """Try IK from random joint angles; return the solution closest to prefer.

    A pose has several joint solutions. The one near a natural posture keeps the roll
    joints small. Returns (q, reached). Stops after `wanted` solutions.
    """
    prefer = np.asarray(prefer, dtype=float)
    solutions = []
    for _ in range(tries):
        seed = kinematics.lower + (kinematics.upper - kinematics.lower) * rng.random(
            len(kinematics.lower))
        seed[1] = 0.0
        seed[3] = 0.0
        seed[5] = 0.0
        q, reached = solve_ik(kinematics, target, seed, iterations=200, tolerance=tolerance)
        if reached:
            solutions.append(q)
        if len(solutions) >= wanted:
            break
    if not solutions:
        return prefer, False
    best = solutions[0]
    for q in solutions[1:]:
        if np.linalg.norm(q - prefer) < np.linalg.norm(best - prefer):
            best = q
    return best, True
