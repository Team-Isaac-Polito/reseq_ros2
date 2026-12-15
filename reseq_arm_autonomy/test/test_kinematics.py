import math

import numpy as np
import pytest

from reseq_arm_autonomy import kinematics as k

# Joint angles read from the running sim, and the camera pose TF reported for them.
SIM_Q = [-1.17e-8, 1.27e-11, -0.020879, 1.2e-10, 0.116184, -7.27e-10]
SIM_CAMERA_XYZ = [0.078, 0.0, 0.152]


def test_forward_kinematics_matches_tf_from_the_sim(arm):
    pose = arm.camera.forward(np.array(SIM_Q))
    assert pose[:3, 3] == pytest.approx(SIM_CAMERA_XYZ, abs=1e-3)
    # The camera looks forward with a small downward pitch from the sagging wrist.
    assert pose[0, 0] > 0.99


def test_chain_has_six_joints_in_the_controller_order(arm):
    assert arm.joint_names == [
        'mod1__base_pitch_arm_joint', 'mod1__base_roll_arm_joint',
        'mod1__elbow_pitch_arm_joint', 'mod1__forearm_roll_arm_joint',
        'mod1__wrist_pitch_arm_joint', 'mod1__wrist_roll_arm_joint']


def test_unknown_tip_link_raises(urdf_text):
    with pytest.raises(ValueError):
        k.chain_from_urdf(urdf_text, 'no_such_link')


def test_jacobian_matches_a_small_move(arm):
    q = np.array([0.8, 0.1, 1.2, -0.2, 0.5, 0.3])
    dq = np.array([0.001, -0.002, 0.001, 0.002, -0.001, 0.001])
    jacobian = arm.tip.jacobian(q)
    moved = arm.tip.forward(q + dq)[:3, 3] - arm.tip.forward(q)[:3, 3]
    assert jacobian[:3] @ dq == pytest.approx(moved, abs=1e-5)


def test_ik_reaches_a_pose_that_is_reachable(arm):
    q_true = np.array([1.0, 0.1, 1.5, 0.1, 0.6, 0.0])
    target = arm.tip.forward(q_true)
    start = q_true + np.array([0.1, -0.05, 0.1, 0.05, -0.05, 0.0])
    q, reached = k.solve_ik(arm.tip, target, start)
    assert reached
    assert np.linalg.norm(arm.tip.forward(q)[:3, 3] - target[:3, 3]) < 2e-3


def test_ik_never_leaves_the_joint_limits_for_an_unreachable_pose(arm):
    target = np.eye(4)
    target[:3, 3] = [3.0, 0.0, 0.0]
    q, reached = k.solve_ik(arm.tip, target, np.zeros(6), iterations=40)
    assert not reached
    assert np.all(q >= arm.tip.lower - 1e-9)
    assert np.all(q <= arm.tip.upper + 1e-9)


def test_tool_tip_is_ahead_of_the_camera(arm):
    q = np.array([1.0, 0.0, 1.5, 0.0, 0.6, 0.0])
    camera = arm.camera.forward(q)
    tip = arm.tip.forward(q)
    ahead = camera[:3, :3].T @ (tip[:3, 3] - camera[:3, 3])
    assert ahead == pytest.approx([0.4, 0.0, 0.0], abs=2e-3)
    assert tip[:3, :3] == pytest.approx(camera[:3, :3])


def test_rotation_vector_round_trip():
    for angle in (0.0, 0.3, 1.5, math.pi - 1e-8):
        axis = np.array([1.0, 2.0, 2.0]) / 3.0
        rotation = k.rotation_about_axis(axis, angle)
        assert np.linalg.norm(k.rotation_vector(rotation)) == pytest.approx(angle, abs=1e-5)


def test_damped_step_is_small_near_a_singularity():
    jacobian = np.diag([1.0, 1.0, 1e-6])
    step = k.damped_step(jacobian, np.array([0.0, 0.0, 1.0]), damping=0.05)
    assert np.linalg.norm(step) < 1e-2


def test_multistart_returns_the_solution_nearest_the_preferred_posture(arm):
    rng = np.random.default_rng(0)
    q_true = np.array([1.3, 0.0, 2.2, 0.0, 0.95, 0.0])
    target = arm.tip.forward(q_true)
    q, reached = k.solve_ik_multistart(arm.tip, target, rng, q_true, tries=20)
    assert reached
    assert np.linalg.norm(q - q_true) < 0.2
