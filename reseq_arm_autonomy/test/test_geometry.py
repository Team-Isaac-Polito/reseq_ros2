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


def test_touch_inside_the_hole(target):
    touch = layout.touch_targets()[0]
    tip = geometry.touch_goal_tip_pose(touch, 0.012)
    ok, metrics = geometry.touch_success(tip[:3, 3], touch)
    assert ok
    assert metrics['depth_m'] == pytest.approx(0.012)
    assert metrics['radial_m'] == pytest.approx(0.0, abs=1e-9)


def test_touch_outside_radius_or_depth_fails():
    touch = layout.touch_targets()[0]
    inside = geometry.touch_goal_tip_pose(touch, 0.01)[:3, 3]
    off_axis = inside + np.array([0.0, layout.HOLE_DIAMETER, 0.0])
    in_front = geometry.touch_goal_tip_pose(touch, -0.02)[:3, 3]
    too_deep = geometry.touch_goal_tip_pose(touch, layout.HOLE_DEPTH + 0.01)[:3, 3]
    assert not geometry.touch_success(off_axis, touch)[0]
    assert not geometry.touch_success(in_front, touch)[0]
    assert not geometry.touch_success(too_deep, touch)[0]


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
