import numpy as np
import pytest

from reseq_arm_autonomy.executor import JointServo, MovePlanner, Plan, ProgressWatch
from reseq_arm_autonomy.experts import expert_move, still_move
from reseq_arm_autonomy.moves import Move, apply_move
from reseq_arm_autonomy.parameters import DEFAULTS

Q_RAISED = np.array([1.3, 0.0, 2.2, 0.0, 0.95, 0.0])


@pytest.fixture
def cfg():
    return dict(DEFAULTS)


@pytest.fixture
def planner(arm, cfg):
    return MovePlanner(arm.tip, cfg)


def test_small_forward_move_is_planned(planner, arm):
    plan = planner.plan(Q_RAISED, Move(translation=np.array([0.01, 0.0, 0.0])))
    assert plan.ok
    start = arm.tip.forward(Q_RAISED)[:3, 3]
    end = arm.tip.forward(plan.q_target)[:3, 3]
    assert end[0] - start[0] == pytest.approx(0.01, abs=0.004)


def test_zero_move_gives_the_same_joints(planner):
    plan = planner.plan(Q_RAISED, Move())
    assert plan.ok
    assert plan.q_target == pytest.approx(Q_RAISED, abs=1e-3)


def test_big_move_is_clipped_and_flagged(planner, arm):
    plan = planner.plan(Q_RAISED, Move(translation=np.array([0.0, 0.0, -0.5])))
    assert plan.clipped
    if plan.ok:
        moved = np.linalg.norm(
            arm.tip.forward(plan.q_target)[:3, 3] - arm.tip.forward(Q_RAISED)[:3, 3])
        assert moved <= DEFAULTS['max_step_translation_m'] + 0.01


def test_move_out_of_the_workspace_is_rejected(planner, cfg):
    cfg['workspace_high'] = [0.0, 0.45, 0.70]
    tight = MovePlanner(planner.arm, cfg)
    plan = tight.plan(Q_RAISED, Move(translation=np.array([0.02, 0.0, 0.0])))
    assert not plan.ok
    assert plan.reason == 'outside_workspace'


def test_non_finite_move_is_rejected(planner):
    plan = planner.plan(Q_RAISED, Move(translation=np.array([np.nan, 0.0, 0.0])))
    assert not plan.ok and plan.reason == 'move_not_finite'


def test_unreachable_target_is_rejected_not_guessed(arm, cfg):
    cfg['workspace_high'] = [5.0, 5.0, 5.0]
    cfg['max_step_translation_m'] = 3.0
    planner = MovePlanner(arm.tip, cfg)
    plan = planner.plan(Q_RAISED, Move(translation=np.array([2.0, 0.0, 0.0])))
    assert not plan.ok
    assert plan.reason in ('ik_failed', 'joint_jump', 'joint_limit')


def test_servo_velocity_is_capped_and_points_to_the_target(arm, cfg):
    servo = JointServo(arm.tip, cfg)
    velocity = servo.velocity(np.zeros(6), np.array([1.0, -1.0, 0.0, 0.0, 0.0, 0.0]))
    assert velocity[0] == pytest.approx(cfg['max_joint_speed'])
    assert velocity[1] == pytest.approx(-cfg['max_joint_speed'])
    assert velocity[2] == 0.0


def test_servo_velocity_respects_slow_wrist_joints(arm, cfg):
    cfg['max_joint_speed'] = 5.0
    servo = JointServo(arm.tip, cfg)
    velocity = servo.velocity(np.zeros(6), np.full(6, 3.0))
    assert np.all(np.abs(velocity) <= arm.tip.max_velocity * 0.5 + 1e-9)


def test_servo_reached(arm, cfg):
    servo = JointServo(arm.tip, cfg)
    assert servo.reached(np.zeros(6), np.full(6, 0.005))
    assert not servo.reached(np.zeros(6), np.full(6, 0.05))


def test_progress_watch_reports_a_stuck_servo():
    watch = ProgressWatch(stuck_timeout_s=2.0)
    assert not watch.update(1.0, 0.0)
    assert not watch.update(0.5, 1.0)
    assert not watch.update(0.5, 2.5)
    assert watch.update(0.5, 3.6)


def goal_for(arm, translation):
    return apply_move(arm.tip.forward(Q_RAISED), Move(translation=np.array(translation)))


def test_expert_moves_toward_the_goal_and_finishes(arm):
    goal = goal_for(arm, [0.03, 0.01, -0.02])
    move = expert_move(arm.tip.forward(Q_RAISED), goal)
    assert not move.done
    assert move.translation == pytest.approx([0.03, 0.01, -0.02], abs=1e-9)
    assert expert_move(goal, goal).done


def test_still_policy_never_moves():
    assert still_move().is_zero()


def test_expert_converges_through_the_planner(arm, cfg):
    planner = MovePlanner(arm.tip, cfg)
    q = Q_RAISED.copy()
    goal = goal_for(arm, [-0.04, 0.02, 0.0])
    for _ in range(40):
        move = expert_move(arm.tip.forward(q), goal)
        if move.done:
            break
        plan = planner.plan(q, move)
        assert plan.ok
        q = plan.q_target
    assert move.done


def test_planner_retries_a_failed_step_at_a_smaller_size(arm, cfg, monkeypatch):
    planner = MovePlanner(arm.tip, cfg)
    sizes = []
    real_plan_step = planner.plan_step

    def fail_the_full_step(q, step, clipped):
        sizes.append(float(np.linalg.norm(step.translation)))
        if len(sizes) == 1:
            return Plan(False, 'ik_failed', clipped=clipped)
        return real_plan_step(q, step, clipped)

    monkeypatch.setattr(planner, 'plan_step', fail_the_full_step)
    plan = planner.plan(Q_RAISED, Move(translation=np.array([0.01, 0.0, 0.0])))
    assert plan.ok
    assert sizes[1] == pytest.approx(sizes[0] / 2)


def test_planner_reports_the_first_reason_when_every_size_fails(arm, cfg, monkeypatch):
    planner = MovePlanner(arm.tip, cfg)
    reasons = iter(['ik_failed', 'joint_jump', 'joint_limit'])
    monkeypatch.setattr(
        planner, 'plan_step', lambda q, step, clipped: Plan(False, next(reasons)))
    plan = planner.plan(Q_RAISED, Move(translation=np.array([0.01, 0.0, 0.0])))
    assert not plan.ok and plan.reason == 'ik_failed'


def test_random_moves_have_the_full_allowed_size_and_are_reproducible():
    from reseq_arm_autonomy.experts import random_move

    first = random_move(np.random.default_rng(1), 0.02, 0.1)
    again = random_move(np.random.default_rng(1), 0.02, 0.1)
    assert np.linalg.norm(first.translation) == pytest.approx(0.02)
    assert np.linalg.norm(first.rotation) == pytest.approx(0.1)
    assert first.translation == pytest.approx(again.translation)
    assert not first.done


def test_random_policy_never_says_done_and_changes_direction():
    from reseq_arm_autonomy.policies import make_policy

    policy = make_policy('random', {'seed': 3}, 5.0, 4)
    moves = [policy.decide(None, None, '', None)[0] for _ in range(20)]
    assert not any(move.done for move in moves)
    total = sum(move.translation for move in moves)
    assert np.linalg.norm(total) < 20 * 0.02 * 0.6


def test_unknown_model_is_an_error():
    from reseq_arm_autonomy.policies import make_policy

    with pytest.raises(ValueError):
        make_policy('gpt', {}, 5.0, 4)
