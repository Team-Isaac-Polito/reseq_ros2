"""Helpers for the demo video: a Gazebo GUI camera pose and the wrist frame timeline. No ROS."""

import math

import numpy as np

from . import geometry, layout

# The GUI camera stands to the left and behind the robot, looking at the arm and the target.
CAMERA_BACK_M = 0.8
CAMERA_SIDE_M = 0.95
CAMERA_HEIGHT_M = 0.95
AIM_BEFORE_WALL_M = 0.40
AIM_HEIGHT_M = 0.50
# The camera looks at a point between the robot (y = 0) and the target.
AIM_SHARE = 0.5

# Touch: about 65 cm from the hole, in front of the panel, to the side and above, so the
# arm and the tip entering the hole are both in view. The pipes next to the panel (0.3 m away,
# 0.12 m long) must not hide the hole.
TOUCH_BACK_M = 0.45
TOUCH_SIDE_M = 0.45
TOUCH_UP_M = 0.20
TOUCH_AIM_BEFORE_M = 0.0


def looking_at(position, aim):
    """(x, y, z, qx, qy, qz, qw) of a camera at `position` that looks at the point `aim`."""
    position = np.array(position, dtype=float)
    direction = np.array(aim, dtype=float) - position
    yaw = math.atan2(direction[1], direction[0])
    pitch = math.atan2(-direction[2], math.hypot(direction[0], direction[1]))
    qx, qy, qz, qw = geometry.quaternion_from_pose(geometry.yaw_pose(0, 0, 0, yaw))
    # Add the pitch (about the camera's y axis) to the yaw quaternion.
    half = pitch / 2.0
    pitch_q = (0.0, math.sin(half), 0.0, math.cos(half))
    x, y, z, w = quaternion_product((qx, qy, qz, qw), pitch_q)
    return (*position, x, y, z, w)


def gui_camera_pose(target_y):
    """Camera that sees the arm and the target at y = target_y (Inspect)."""
    aim_y = AIM_SHARE * target_y
    position = (-CAMERA_BACK_M, aim_y - CAMERA_SIDE_M, CAMERA_HEIGHT_M)
    aim = (layout.WALL_X - AIM_BEFORE_WALL_M, aim_y, AIM_HEIGHT_M)
    return looking_at(position, aim)


def touch_camera_pose(face):
    """Camera in front of a touch panel, to the side, so the tip entering the hole shows.

    `face` is the front face of the hole. The camera stands on the side away from the robot
    (y = 0) so the arm does not hide the hole.
    """
    side = 1.0 if face[1] >= 0.0 else -1.0
    position = (face[0] - TOUCH_BACK_M, face[1] + side * TOUCH_SIDE_M, face[2] + TOUCH_UP_M)
    aim = (face[0] - TOUCH_AIM_BEFORE_M, face[1], face[2])
    return looking_at(position, aim)


def quaternion_product(a, b):
    """Hamilton product of two quaternions given as (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def frame_durations(times, end_time):
    """How long each frame stays on screen: until the next frame, the last until end_time."""
    durations = []
    for index, start in enumerate(times):
        if index + 1 < len(times):
            stop = times[index + 1]
        else:
            stop = end_time
        durations.append(max(stop - start, 0.04))
    return durations


def concat_listing(paths, durations):
    """Text of an ffmpeg concat-demuxer file that shows each image for its duration."""
    lines = []
    for path, duration in zip(paths, durations, strict=True):
        lines.append(f"file '{path}'")
        lines.append(f'duration {duration:.3f}')
    # The demuxer ignores the last duration unless the last file is repeated.
    lines.append(f"file '{paths[-1]}'")
    return '\n'.join(lines) + '\n'


def camera_pose_for(task, seed, style='close'):
    """(x, y, z, qx, qy, qz, qw) of the demo camera for the first trial of (task, seed).

    style 'close' is close to the panel for touch; style 'wide' shows the arm and the wall.
    """
    from . import trials

    planned = trials.make_trials(task, 1, seed, 'approach')[0]
    target = layout.find_target(planned.target)
    if task == 'touch' and style == 'close':
        return touch_camera_pose(target.position)
    return gui_camera_pose(float(target.position[1]))


def camera_request(task, seed, style='close'):
    """The text for `gz service -s /world/dexterity/set_pose` that moves the demo camera."""
    x, y, z, qx, qy, qz, qw = camera_pose_for(task, seed, style)
    return (f'name: "{DEMO_CAMERA_NAME}", position: {{x: {x:.3f}, y: {y:.3f}, z: {z:.3f}}}, '
            f'orientation: {{x: {qx:.5f}, y: {qy:.5f}, z: {qz:.5f}, w: {qw:.5f}}}')


# The physical end of the beak in the wrist link frame (the longest point of beak_body.STL and
# the beak finger). The virtual tool tip is layout.TOOL_TIP_IN_WRIST, 350 mm further on.
BEAK_END_IN_WRIST = (0.0, 0.0, 0.2005)
CAMERA_FOV_RAD = 1.0
CAMERA_SIZE = (1280, 720)


def project(point, camera_pose, size=CAMERA_SIZE, fov=CAMERA_FOV_RAD):
    """Pixel (u, v) of a world point seen by the demo camera, or None if it is behind it.

    camera_pose is (x, y, z, qx, qy, qz, qw). The camera looks along its x axis, y is left.
    """
    world_from_camera = geometry.pose_from_quaternion(camera_pose[:3], *camera_pose[3:])
    local = np.linalg.inv(world_from_camera) @ np.array([*point, 1.0])
    if local[0] < 0.05:
        return None
    focal = (size[0] / 2.0) / math.tan(fov / 2.0)
    u = size[0] / 2.0 - focal * local[1] / local[0]
    v = size[1] / 2.0 - focal * local[2] / local[0]
    return u, v


# A third-person camera for the demo video. It is a model with no visual and no collision, so
# the wrist camera and the physics never see it. The GUI window is too slow to record while
# a trial runs, so the video comes from this sensor instead.
DEMO_CAMERA_NAME = 'demo_camera'
DEMO_CAMERA_TOPIC = 'demo_cam'
DEMO_CAMERA_MODEL = f"""
    <model name="{DEMO_CAMERA_NAME}">
      <static>true</static>
      <pose>-1 -1 1 0 0 0.6</pose>
      <link name="link">
        <sensor name="{DEMO_CAMERA_NAME}" type="camera">
          <always_on>true</always_on>
          <update_rate>10</update_rate>
          <topic>{DEMO_CAMERA_TOPIC}</topic>
          <camera>
            <horizontal_fov>{CAMERA_FOV_RAD}</horizontal_fov>
            <image><width>{CAMERA_SIZE[0]}</width><height>{CAMERA_SIZE[1]}</height></image>
            <clip><near>0.05</near><far>30</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
"""


def add_demo_camera(world_text):
    """The world file text with the demo camera model added before the end of the world."""
    end = world_text.rindex('</world>')
    return world_text[:end] + DEMO_CAMERA_MODEL + world_text[end:]


if __name__ == '__main__':
    import sys

    style = sys.argv[3] if len(sys.argv) > 3 else 'close'
    print(camera_request(sys.argv[1], int(sys.argv[2]), style))
