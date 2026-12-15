import math

import numpy as np
import pytest

from reseq_arm_autonomy import geometry, layout
from reseq_arm_autonomy.kinematics import rotation_about_axis, transform_from


def good_camera(target):
    return geometry.inspect_goal_pose(target, 0.30)


def moved(pose, offset_in_camera):
    result = pose.copy()
    result[:3, 3] = pose[:3, 3] + pose[:3, :3] @ np.array(offset_in_camera)
    return result


def turned(pose, axis, angle):
    result = pose.copy()
    result[:3, :3] = pose[:3, :3] @ rotation_about_axis(axis, angle)
    return result


@pytest.fixture
def target():
    return layout.inspect_targets()[1]


def test_inspect_succeeds_from_the_expert_goal_pose(target):
    ok, metrics = geometry.inspect_success(good_camera(target), target)
    assert ok
    assert metrics['distance_m'] == pytest.approx(0.30)
    assert metrics['angle_rad'] == pytest.approx(0.0, abs=1e-9)


def test_inspect_fails_when_too_far(target):
    camera = moved(good_camera(target), [-0.2, 0, 0])
    ok, metrics = geometry.inspect_success(camera, target)
    assert not ok and not metrics['close']


def test_inspect_fails_when_looking_along_the_pipe_at_a_bad_angle(target):
    camera = turned(good_camera(target), [0, 0, 1], math.radians(14))
    ok, metrics = geometry.inspect_success(camera, target)
    assert not ok and not metrics['aligned']


def test_inspect_fails_when_the_sign_is_off_center(target):
    camera = moved(good_camera(target), [0, 0.12, 0])
    ok, _ = geometry.inspect_success(camera, target)
    assert not ok


def test_inspect_fails_when_the_pipe_wall_blocks_the_view(target):
    # Aimed at the sign but shifted sideways: the line of sight hits the pipe wall.
    camera = moved(good_camera(target), [0, 0.15, 0])
    camera = turned(camera, [0, 0, 1], -math.atan2(0.15, 0.42))
    ok, metrics = geometry.inspect_success(camera, target)
    assert not metrics['clear_view']
    assert not ok


def test_sign_behind_the_camera_has_no_image_position(target):
    camera = turned(good_camera(target), [0, 0, 1], math.pi)
    assert geometry.project_to_image(camera, layout.sign_center(target)) is None
    ok, _ = geometry.inspect_success(camera, target)
    assert not ok


def test_touch_on_the_face_at_the_hole_succeeds():
    touch = layout.touch_targets()[0]
    tip = geometry.touch_goal_beak_pose(touch, 0.001)
    ok, metrics = geometry.touch_success(tip[:3, 3], touch)
    assert ok
    assert metrics['gap_m'] == pytest.approx(0.001)
    assert metrics['radial_m'] == pytest.approx(0.0, abs=1e-9)


def test_touch_limits_are_the_named_constants():
    touch = layout.touch_targets()[0]
    on_face = geometry.touch_goal_beak_pose(touch, 0.0)[:3, 3]
    # Just inside and just outside the radial limit (in the panel plane).
    inside = on_face + np.array([0.0, geometry.TOUCH_MAX_RADIAL_M - 0.001, 0.0])
    outside = on_face + np.array([0.0, geometry.TOUCH_MAX_RADIAL_M + 0.001, 0.0])
    assert geometry.touch_success(inside, touch)[0]
    assert not geometry.touch_success(outside, touch)[0]
    # Just inside and just outside the gap limit (in front of the face).
    near = geometry.touch_goal_beak_pose(touch, geometry.TOUCH_MAX_GAP_M - 0.001)[:3, 3]
    far = geometry.touch_goal_beak_pose(touch, geometry.TOUCH_MAX_GAP_M + 0.001)[:3, 3]
    assert geometry.touch_success(near, touch)[0]
    assert not geometry.touch_success(far, touch)[0]


def test_touch_fails_when_far_in_front_or_deep_in_the_panel():
    touch = layout.touch_targets()[0]
    in_front = geometry.touch_goal_beak_pose(touch, 0.05)[:3, 3]
    inside_panel = geometry.touch_goal_beak_pose(touch, -0.02)[:3, 3]
    assert not geometry.touch_success(in_front, touch)[0]
    assert not geometry.touch_success(inside_panel, touch)[0]


def test_quaternion_round_trip():
    axis = np.array([1.0, 1.0, 0.0]) / math.sqrt(2.0)
    pose = transform_from(rotation_about_axis(axis, 1.0), [1, 2, 3])
    x, y, z, w = geometry.quaternion_from_pose(pose)
    back = geometry.pose_from_quaternion([1, 2, 3], x, y, z, w)
    assert back == pytest.approx(pose, abs=1e-9)


def test_camera_pose_for_tip_inverts_the_tool_offset():
    offset = transform_from(np.eye(3), [0.4, 0.0, 0.0])
    camera = geometry.yaw_pose(0.2, 0.0, 0.6, 0.0)
    tip = camera @ offset
    assert geometry.camera_pose_for_tip(tip, offset) == pytest.approx(camera)
