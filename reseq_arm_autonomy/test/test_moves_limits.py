import numpy as np
import pytest

from reseq_arm_autonomy.kinematics import rotation_about_axis, transform_from
from reseq_arm_autonomy.limits import (
    Workspace,
    joints_inside,
    largest_joint_jump,
    limit_joint_velocity,
    too_old,
)
from reseq_arm_autonomy.moves import Move, apply_move, clip_move, is_finite_move, relative_move


def yawed(angle):
    return transform_from(rotation_about_axis([0, 0, 1], angle), [0.1, 0.2, 0.3])


def test_translation_is_in_the_tool_frame():
    pose = yawed(np.pi / 2)  # the tool points along base +Y
    moved = apply_move(pose, Move(translation=np.array([0.1, 0.0, 0.0])))
    assert moved[:3, 3] == pytest.approx([0.1, 0.3, 0.3])


def test_rotation_is_about_the_tool_axes():
    pose = yawed(0.0)
    moved = apply_move(pose, Move(rotation=np.array([0.0, 0.0, np.pi / 2])))
    assert moved[:3, 0] == pytest.approx([0.0, 1.0, 0.0], abs=1e-9)
    assert moved[:3, 3] == pytest.approx(pose[:3, 3])


def test_relative_move_is_the_inverse_of_apply_move():
    pose = yawed(0.4)
    move = Move(translation=np.array([0.02, -0.01, 0.03]), rotation=np.array([0.1, -0.2, 0.05]))
    target = apply_move(pose, move)
    found = relative_move(pose, target)
    assert found.translation == pytest.approx(move.translation, abs=1e-9)
    assert found.rotation == pytest.approx(move.rotation, abs=1e-9)


def test_clip_move_scales_translation_and_rotation_separately():
    move = Move(translation=np.array([0.3, 0.4, 0.0]), rotation=np.array([0.0, 0.0, 1.0]))
    clipped = clip_move(move, 0.05, 0.2)
    assert np.linalg.norm(clipped.translation) == pytest.approx(0.05)
    assert clipped.translation[1] / clipped.translation[0] == pytest.approx(4 / 3)
    assert np.linalg.norm(clipped.rotation) == pytest.approx(0.2)


def test_small_moves_are_not_changed_by_clipping():
    move = Move(translation=np.array([0.01, 0.0, 0.0]))
    assert clip_move(move, 0.05, 0.2).translation == pytest.approx(move.translation)


@pytest.mark.parametrize('bad', [float('nan'), float('inf')])
def test_non_finite_moves_are_detected(bad):
    assert not is_finite_move(Move(translation=np.array([bad, 0.0, 0.0])))
    assert not is_finite_move(Move(rotation=np.array([0.0, bad, 0.0])))
    assert is_finite_move(Move())


def test_zero_move_is_zero():
    assert Move().is_zero()
    assert not Move(translation=np.array([0.0, 0.0, 0.001])).is_zero()


def test_workspace_contains_and_clamps():
    box = Workspace([0, -1, 0], [1, 1, 1])
    assert box.contains([0.5, 0.0, 0.5])
    assert not box.contains([1.1, 0.0, 0.5])
    assert box.clamp([1.5, -2.0, 0.5]) == pytest.approx([1.0, -1.0, 0.5])


def test_joint_limit_margin():
    lower = np.array([-1.0, -1.0])
    upper = np.array([1.0, 1.0])
    assert joints_inside([0.0, 0.9], lower, upper, 0.05)
    assert not joints_inside([0.0, 0.98], lower, upper, 0.05)


def test_largest_joint_jump():
    assert largest_joint_jump([0, 0, 0], [0.1, -0.4, 0.2]) == pytest.approx(0.4)


def test_old_or_missing_data_is_too_old():
    assert too_old(None, 10.0, 1.0)
    assert too_old(5.0, 10.0, 1.0)
    assert not too_old(9.5, 10.0, 1.0)


def test_joint_velocity_is_limited_by_speed_and_joint_limits():
    velocity = limit_joint_velocity(np.array([5.0, -5.0, 0.1]), 0.6, np.array([2.0, 0.5, 2.0]))
    assert velocity == pytest.approx([0.6, -0.5, 0.1])
