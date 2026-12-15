"""Build LAP-3B requests and turn its answers into moves. Pure numpy, no ROS.

LAP (arXiv 2602.10556) was trained on DROID-like data: a state of position, a 6D
rotation and a gripper value, two 224x224 images, and end effector deltas in the robot
base frame. The base frame of Rese.Q is arm_base_link (+X forward, +Y left, +Z up).

DROID has the tool pointing down. Rese.Q's tool points forward. The option
`orientation='droid'` writes the orientation as if the tool were rotated to the DROID
convention (see DROID_FROM_TOOL), 'tool' writes the real orientation.
"""

import numpy as np

from .kinematics import rotation_vector
from .moves import Move

IMAGE_SIZE = 224

# R_droid = R_tool @ DROID_FROM_TOOL: DROID x is our up, y is our right, z is our forward.
DROID_FROM_TOOL = np.array([[0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]])

IMAGE_VARIANTS = ('wrist_both', 'wrist_as_external', 'wrist_slot_only')
ORIENTATIONS = ('droid', 'tool')
FRAMES = ('robot base frame', 'end effector frame')

# The beak value that DROID calls open. Our beak stays open for these tasks.
GRIPPER_OPEN = 0.0


def resize_with_pad(image):
    """Resize an HxWx3 uint8 image to 224x224, keeping the aspect ratio (black bars)."""
    from PIL import Image

    height, width = image.shape[:2]
    scale = IMAGE_SIZE / max(height, width)
    new_size = (max(1, round(width * scale)), max(1, round(height * scale)))
    resized = Image.fromarray(image).resize(new_size, Image.BILINEAR)
    canvas = np.zeros((IMAGE_SIZE, IMAGE_SIZE, 3), dtype=np.uint8)
    top = (IMAGE_SIZE - new_size[1]) // 2
    left = (IMAGE_SIZE - new_size[0]) // 2
    canvas[top:top + new_size[1], left:left + new_size[0]] = np.asarray(resized)
    return canvas


def state_rotation(tip_pose, orientation):
    rotation = tip_pose[:3, :3]
    if orientation == 'droid':
        return rotation @ DROID_FROM_TOOL
    return rotation


def euler_xyz(rotation):
    """Extrinsic x-y-z Euler angles (scipy 'xyz'), as the DROID scripts use."""
    pitch = -np.arcsin(max(-1.0, min(1.0, rotation[2, 0])))
    if abs(rotation[2, 0]) < 0.999999:
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = np.arctan2(-rotation[1, 2], rotation[1, 1])
        yaw = 0.0
    return np.array([roll, pitch, yaw])


def build_request(image_rgb, tip_pose, prompt, image_variant='wrist_both',
                  orientation='droid', frame='robot base frame'):
    """The observation dictionary that the LAP policy server expects."""
    if image_variant not in IMAGE_VARIANTS:
        raise ValueError(f'image_variant must be one of {IMAGE_VARIANTS}')
    if orientation not in ORIENTATIONS:
        raise ValueError(f'orientation must be one of {ORIENTATIONS}')
    if frame not in FRAMES:
        raise ValueError(f'frame must be one of {FRAMES}')
    image = resize_with_pad(image_rgb)
    rotation = state_rotation(tip_pose, orientation)
    rot6d = np.concatenate([rotation[:, 0], rotation[:, 1]])
    cartesian = np.concatenate([tip_pose[:3, 3], rot6d])
    gripper = np.array([GRIPPER_OPEN])
    observation = {
        'cartesian_position': cartesian.astype(np.float64),
        'gripper_position': gripper,
        'joint_position': np.zeros(7),
        'state': np.concatenate([cartesian, gripper]).astype(np.float64),
        'euler': euler_xyz(rotation),
    }
    if image_variant == 'wrist_both':
        observation['base_0_rgb'] = image
        observation['left_wrist_0_rgb'] = image
    elif image_variant == 'wrist_as_external':
        observation['base_0_rgb'] = image
    else:
        observation['left_wrist_0_rgb'] = image
        observation['base_0_rgb'] = np.zeros_like(image)
    request = {'observation': observation, 'prompt': prompt}
    if frame != 'robot base frame':
        request['frame_description'] = frame
    return request


def euler_to_rotation(euler):
    """Rotation matrix of extrinsic x-y-z Euler angles."""
    roll, pitch, yaw = euler
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def parse_response(response, tip_pose, orientation, rows_executed, frame='robot base frame'):
    """Turn a LAP answer into one Move in the tool frame.

    The answer is a chunk of rows [dx, dy, dz, droll, dpitch, dyaw, gripper], each the
    offset from the current pose. The first rows_executed rows are used: the last of them
    is the offset to reach. A bad answer raises ValueError.
    """
    if 'actions' not in response:
        raise ValueError('LAP answer has no actions')
    actions = np.asarray(response['actions'], dtype=float)
    if actions.ndim == 1:
        actions = actions[None, :]
    if actions.ndim != 2 or actions.shape[0] < 1 or actions.shape[1] < 6:
        raise ValueError(f'Unexpected LAP actions shape {actions.shape}')
    if not np.all(np.isfinite(actions)):
        raise ValueError('LAP actions are not finite')
    row = actions[min(rows_executed, actions.shape[0]) - 1]
    rotation_tool = tip_pose[:3, :3]
    delta_position = row[:3]
    if frame == 'robot base frame':
        translation = rotation_tool.T @ delta_position
    else:
        translation = delta_position
    delta_rotation = euler_to_rotation(row[3:6])
    if orientation == 'droid':
        delta_rotation = DROID_FROM_TOOL @ delta_rotation @ DROID_FROM_TOOL.T
    return Move(translation=translation, rotation=rotation_vector(delta_rotation))

