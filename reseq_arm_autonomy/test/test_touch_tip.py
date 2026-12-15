import numpy as np
import pytest

from reseq_arm_autonomy import geometry, layout, trials
from reseq_arm_autonomy.executor import MovePlanner
from reseq_arm_autonomy.experts import EXPERT_TOLERANCE, TOUCH_EXPERT_TOLERANCE, expert_move
from reseq_arm_autonomy.moves import Move, apply_move
from reseq_arm_autonomy.parameters import DEFAULTS
from reseq_arm_autonomy.policies import make_policy

Q = np.array([1.3, 0.0, 2.2, 0.0, 0.95, 0.0])


def test_the_move_reference_point_is_the_same_for_both_tasks(arm):
    # One model serves both tasks, so a move must mean the same tool motion in both.
    camera = arm.camera.forward(Q)
    tip_in_camera = np.linalg.inv(camera) @ arm.tip.forward(Q)
    expected = (arm.wrist_from_camera[:3, :3].T
                @ (np.array(layout.TOOL_REFERENCE_IN_WRIST) - arm.wrist_from_camera[:3, 3]))
    assert tip_in_camera[:3, 3] == pytest.approx(expected, abs=1e-9)


def test_the_planner_moves_the_reference_point_by_the_asked_amount(arm):
    cfg = dict(DEFAULTS)
    move = Move(translation=np.array([0.01, -0.005, 0.0]))
    plan = MovePlanner(arm.tip, cfg).plan(Q, move)
    assert plan.ok
    reached = arm.tip.forward(plan.q_target)
    wanted = apply_move(arm.tip.forward(Q), move)
    assert reached[:3, 3] == pytest.approx(wanted[:3, 3], abs=3e-3)


def test_beak_is_ahead_of_the_camera_and_behind_the_reference_point(arm):
    # The beak ends at z = 0.2006 in the wrist frame, the camera sits at 0.15, the reference
    # point at 0.55: the beak is 0.35 m behind the reference point along the tool axis.
    shift = arm.beak_in_tip[:3, 3]
    assert shift[0] == pytest.approx(-(layout.TOOL_REFERENCE_IN_WRIST[2]
                                       - layout.BEAK_TIP_IN_WRIST[2]), abs=1e-6)
    assert np.linalg.norm(shift) == pytest.approx(0.3533, abs=2e-3)


def test_beak_and_reference_conversions_round_trip(arm):
    tip = arm.tip.forward(Q)
    assert arm.tip_pose_from_beak(arm.beak_pose_from_tip(tip)) == pytest.approx(tip)


def test_expert_move_puts_the_beak_on_the_hole(arm):
    target = layout.touch_targets()[1]
    goal = trials.goal_tip_in_world('touch', target, arm)
    start = goal.copy()
    start[:3, 3] += np.array([-0.08, 0.05, 0.03])
    move = expert_move(start, goal, TOUCH_EXPERT_TOLERANCE)
    reached = arm.beak_pose_from_tip(apply_move(start, move))
    metrics = geometry.touch_metrics(reached[:3, 3], target)
    assert metrics['radial_m'] < 0.001
    assert metrics['gap_m'] == pytest.approx(geometry.TOUCH_GOAL_GAP_M, abs=0.001)


def test_touch_expert_stops_closer_than_the_inspect_expert():
    arguments = {'goal_tip': np.eye(4), 'task': 'touch'}
    touch = make_policy('expert', arguments, 10.0, None)
    inspect = make_policy('expert', dict(arguments, task='inspect'), 10.0, None)
    assert touch.tolerance == TOUCH_EXPERT_TOLERANCE
    assert inspect.tolerance == EXPERT_TOLERANCE
    assert touch.tolerance[0] < inspect.tolerance[0]
    assert touch.tolerance[1] < inspect.tolerance[1]


def test_touch_expert_done_check_looks_at_the_beak(arm):
    goal = np.eye(4)
    # A rotation of 0.02 rad about the reference point moves the beak 7 mm.
    current = apply_move(goal, Move(rotation=np.array([0.0, 0.0, 0.02])))
    assert expert_move(current, goal, TOUCH_EXPERT_TOLERANCE).done
    assert not expert_move(current, goal, TOUCH_EXPERT_TOLERANCE, arm.beak_in_tip).done


def test_touch_expert_ignores_a_small_error_along_the_tool_axis(arm):
    goal = np.eye(4)
    close = apply_move(goal, Move(translation=np.array([-0.002, 0.0, 0.0])))
    far = apply_move(goal, Move(translation=np.array([-0.006, 0.0, 0.0])))
    sideways = apply_move(goal, Move(translation=np.array([0.0, 0.008, 0.0])))
    assert expert_move(close, goal, TOUCH_EXPERT_TOLERANCE, arm.beak_in_tip).done
    assert not expert_move(far, goal, TOUCH_EXPERT_TOLERANCE, arm.beak_in_tip).done
    assert not expert_move(sideways, goal, TOUCH_EXPERT_TOLERANCE, arm.beak_in_tip).done


def test_touch_precision_settings_are_tighter_than_the_defaults():
    from reseq_arm_autonomy.parameters import TOUCH_PRECISION

    for key, value in TOUCH_PRECISION.items():
        assert value < DEFAULTS[key]


def beak_step(arm, current_tip, goal_tip):
    """How far the beak moves, in the goal frame (forward, sideways), for the expert's step."""
    move = expert_move(current_tip, goal_tip, TOUCH_EXPERT_TOLERANCE, arm.beak_in_tip)
    after = apply_move(current_tip, move)
    goal_beak = goal_tip @ arm.beak_in_tip
    shift = (after @ arm.beak_in_tip)[:3, 3] - (current_tip @ arm.beak_in_tip)[:3, 3]
    local = goal_beak[:3, :3].T @ shift
    return local[0], float(np.linalg.norm(local[1:]))


def tip_at(arm, goal_tip, behind, sideways):
    """A reference-point pose whose beak is behind m before the goal and sideways m off it."""
    beak = goal_tip @ arm.beak_in_tip
    beak[:3, 3] += beak[:3, :3] @ np.array([-behind, sideways, 0.0])
    return beak @ np.linalg.inv(arm.beak_in_tip)


def test_touch_expert_goes_to_the_standoff_then_aligns_then_pushes(arm):
    goal = trials.goal_tip_in_world('touch', layout.touch_targets()[1], arm)
    # Far away and 3 cm off: the step goes toward the standoff point (forward and sideways).
    forward, side = beak_step(arm, tip_at(arm, goal, 0.20, 0.03), goal)
    assert forward > 0.01 and side > 0.001
    # At the standoff with 8 mm sideways error: only a sideways correction.
    forward, side = beak_step(arm, tip_at(arm, goal, 0.10, 0.008), goal)
    assert abs(forward) < 0.002 and side > 0.004
    # At the standoff and aligned: straight in, no sideways motion.
    forward, side = beak_step(arm, tip_at(arm, goal, 0.10, 0.001), goal)
    assert forward > 0.015 and side < 0.0015
    # Pushing in with a small sideways drift: straight in plus the small correction only.
    forward, side = beak_step(arm, tip_at(arm, goal, 0.05, 0.004), goal)
    assert forward > 0.01 and side == pytest.approx(0.004, abs=0.0005)
