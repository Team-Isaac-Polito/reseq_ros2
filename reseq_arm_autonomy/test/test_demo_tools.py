import math

import numpy as np

from reseq_arm_autonomy import demo_tools, geometry


def test_camera_looks_at_the_target():
    pose = demo_tools.gui_camera_pose(0.3)
    position = np.array(pose[:3])
    rotation = geometry.pose_from_quaternion(position, *pose[3:])[:3, :3]
    forward = rotation[:, 0]
    to_target = np.array([demo_tools.layout.WALL_X - demo_tools.AIM_BEFORE_WALL_M,
                          0.3 * demo_tools.AIM_SHARE,
                                demo_tools.AIM_HEIGHT_M]) - position
    to_target = to_target / np.linalg.norm(to_target)
    assert float(forward @ to_target) > 0.99


def test_quaternion_product_with_identity():
    q = (0.1, 0.2, 0.3, math.sqrt(1 - 0.14))
    assert np.allclose(demo_tools.quaternion_product(q, (0, 0, 0, 1)), q)


def test_frame_durations_end_at_the_given_time():
    assert demo_tools.frame_durations([1.0, 2.5, 4.0], 6.0) == [1.5, 1.5, 2.0]


def test_concat_listing_repeats_the_last_file():
    text = demo_tools.concat_listing(['a.jpg', 'b.jpg'], [1.0, 2.0])
    assert text.splitlines() == [
        "file 'a.jpg'", 'duration 1.000', "file 'b.jpg'", 'duration 2.000', "file 'b.jpg'"]


def test_touch_camera_is_close_and_looks_at_the_hole():
    face = np.array([0.66, 0.3, 0.6])
    pose = demo_tools.touch_camera_pose(face)
    position = np.array(pose[:3])
    assert 0.5 < np.linalg.norm(position - face) < 0.8
    # The camera stands on the side away from the robot.
    assert position[1] > face[1]
    rotation = geometry.pose_from_quaternion(position, *pose[3:])[:3, :3]
    to_hole = (face - position) / np.linalg.norm(face - position)
    assert float(rotation[:, 0] @ to_hole) > 0.97


def test_demo_camera_is_added_as_a_sensor_inside_the_world():
    world = '<sdf><world name="dexterity"><model name="x"/></world></sdf>'
    text = demo_tools.add_demo_camera(world)
    assert text.index('demo_camera') < text.index('</world>')
    assert 'type="camera"' in text
    assert text.count('<world') == 1


def test_camera_request_names_the_camera_model():
    request = demo_tools.camera_request('touch', 3)
    assert request.startswith('name: "demo_camera"')
    assert 'orientation' in request


def test_project_puts_the_aim_point_at_the_image_centre():
    pose = demo_tools.camera_pose_for('touch', 3, 'wide')
    # A point on the camera axis lands in the middle of the picture.
    rotation = geometry.pose_from_quaternion(pose[:3], *pose[3:])[:3, :3]
    on_axis = np.array(pose[:3]) + 2.0 * rotation[:, 0]
    u, v = demo_tools.project(on_axis, pose)
    assert abs(u - 640) < 1 and abs(v - 360) < 1


def test_project_ignores_points_behind_the_camera():
    pose = demo_tools.camera_pose_for('inspect', 3, 'wide')
    rotation = geometry.pose_from_quaternion(pose[:3], *pose[3:])[:3, :3]
    behind = np.array(pose[:3]) - 1.0 * rotation[:, 0]
    assert demo_tools.project(behind, pose) is None
