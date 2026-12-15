import json
import math

import numpy as np
import pytest

from reseq_arm_autonomy import geometry, layout, trials
from reseq_arm_autonomy.kinematics import rotation_about_axis, transform_from
from reseq_arm_autonomy.record import TaskRecord
from reseq_arm_autonomy.scoring import HOLD_S, TrialScorer, jsonable


def test_trials_are_reproducible_and_inside_the_spawn_offsets():
    first = trials.make_trials('inspect', 20, seed=3, start_mode='approach')
    again = trials.make_trials('inspect', 20, seed=3, start_mode='approach')
    assert [t.robot_y for t in first] == [t.robot_y for t in again]
    for trial in first:
        target = layout.find_target(trial.target)
        assert abs(trial.robot_x - trials.spawn_center_x(trial.task)) <= trials.SPAWN_X_M
        assert abs(trial.robot_y - target.position[1]) <= trials.SPAWN_Y_M
        assert abs(trial.robot_yaw) <= trials.SPAWN_YAW_RAD


def test_task_picks_the_matching_targets():
    for trial in trials.make_trials('touch', 10, 0, 'stowed'):
        assert trial.target.startswith('touch_')
    for trial in trials.make_trials('inspect', 10, 0, 'stowed'):
        assert trial.target.startswith('inspect_')


def test_approach_starts_that_pass_the_check_never_already_succeed(arm):
    rng = np.random.default_rng(1)
    target = layout.inspect_targets()[0]
    for _ in range(30):
        tip = trials.approach_tip_pose('inspect', target, rng, arm)
        if not trials.start_is_success('inspect', target, tip, arm):
            camera = arm.camera_pose_from_tip(tip)
            assert not geometry.inspect_success(camera, target)[0]


def test_approach_offsets_have_a_minimum_size():
    rng = np.random.default_rng(0)
    for _ in range(50):
        value = trials.signed_uniform(rng, trials.APPROACH_LATERAL_M)
        assert trials.APPROACH_LATERAL_M[0] <= abs(value) <= trials.APPROACH_LATERAL_M[1]


def test_expert_goal_solves_both_tasks(arm):
    inspect = layout.inspect_targets()[2]
    tip = trials.goal_tip_in_world('inspect', inspect, arm)
    assert geometry.inspect_success(arm.camera_pose_from_tip(tip), inspect)[0]
    touch = layout.touch_targets()[1]
    tip = trials.goal_tip_in_world('touch', touch, arm)
    assert geometry.touch_success(arm.beak_pose_from_tip(tip)[:3, 3], touch)[0]


def test_progress_fraction():
    assert trials.progress(0.4, 0.1) == pytest.approx(0.75)
    assert trials.progress(0.4, 0.6) == pytest.approx(-0.5)
    assert trials.progress(None, 0.1) is None
    assert trials.progress(0.0, 0.1) is None


def test_summary_counts_successes_and_reasons():
    results = [
        {'success': True, 'end_reason': 'done: x', 'progress_distance': 0.5, 'steps': 4},
        {'success': False, 'end_reason': 'failed: y', 'progress_distance': None, 'steps': 6},
    ]
    summary = trials.summarize(results)
    assert summary['successes'] == 1 and summary['success_rate'] == 0.5
    assert summary['mean_progress_distance'] == 0.5
    assert summary['mean_steps'] == 5
    assert summary['end_reasons'] == {'done: x': 1, 'failed: y': 1}
    assert trials.summarize([]) == {'trials': 0}


def touch_poses():
    target = layout.touch_targets()[0]
    inside = np.eye(4)
    inside[:3, 3] = geometry.touch_goal_beak_pose(target, 0.002)[:3, 3]
    outside = np.eye(4)
    outside[:3, 3] = geometry.touch_goal_beak_pose(target, 0.1)[:3, 3]
    return target, inside, outside


def test_success_needs_the_region_to_hold_until_the_end():
    target, inside, outside = touch_poses()
    scorer = TrialScorer('touch', target)
    scorer.add(np.eye(4), outside, 0.0)
    scorer.add(np.eye(4), inside, 1.0)
    scorer.add(np.eye(4), inside, 1.0 + HOLD_S / 2)
    assert scorer.ever_inside and not scorer.sustained
    scorer.add(np.eye(4), inside, 1.0 + HOLD_S + 0.1)
    assert scorer.sustained
    values = scorer.progress_values()
    assert values['start_distance_m'] > values['end_distance_m']


def test_passing_through_the_region_is_not_a_success():
    target, inside, outside = touch_poses()
    scorer = TrialScorer('touch', target)
    scorer.add(np.eye(4), outside, 0.0)
    scorer.add(np.eye(4), inside, 1.0)
    scorer.add(np.eye(4), inside, 1.0 + HOLD_S + 0.1)
    scorer.add(np.eye(4), outside, 1.0 + HOLD_S + 0.3)
    assert scorer.ever_held and scorer.ever_inside
    assert not scorer.sustained


def test_a_break_in_the_region_restarts_the_hold():
    target, inside, outside = touch_poses()
    scorer = TrialScorer('touch', target)
    scorer.add(np.eye(4), inside, 0.0)
    scorer.add(np.eye(4), outside, 0.6)
    scorer.add(np.eye(4), inside, 0.7)
    scorer.add(np.eye(4), inside, 0.7 + HOLD_S - 0.1)
    assert not scorer.sustained
    scorer.add(np.eye(4), inside, 0.7 + HOLD_S + 0.1)
    assert scorer.sustained


def test_scorer_with_no_samples_is_not_a_success():
    scorer = TrialScorer('touch', layout.touch_targets()[0])
    assert not scorer.sustained
    assert scorer.progress_values() == {}


def test_best_values_are_kept(arm):
    target = layout.inspect_targets()[0]
    scorer = TrialScorer('inspect', target)
    near = geometry.inspect_goal_pose(target, 0.3)
    far = geometry.inspect_goal_pose(target, 0.6)
    scorer.add(far, far @ arm.tool_from_camera, 0.0)
    scorer.add(near, near @ arm.tool_from_camera, 1.0)
    scorer.add(far, far @ arm.tool_from_camera, 2.0)
    values = scorer.progress_values()
    assert values['best_distance_m'] == pytest.approx(0.3)
    assert values['end_distance_m'] == pytest.approx(0.6)
    assert values['best_angle_rad'] == pytest.approx(0.0, abs=1e-9)


def inspect_margins(arm, standoff, yaw=0.0, lateral=0.0):
    target = layout.inspect_targets()[1]
    camera = geometry.inspect_goal_pose(target, standoff)
    camera = camera @ transform_from(rotation_about_axis([0, 0, 1], yaw), [0, lateral, 0])
    tip = arm.tip_pose_from_camera(camera)
    return trials.start_margins('inspect', target, tip, arm)


def test_start_with_margin_on_every_inspect_condition(arm):
    margins = inspect_margins(arm, 0.65, yaw=0.35, lateral=0.15)
    assert trials.start_has_margin('inspect', margins)


def test_start_just_outside_the_angle_threshold_is_rejected(arm):
    # The old approach starts: 10 degrees off, close, centered. Not clear enough.
    margins = inspect_margins(arm, 0.35, yaw=0.175)
    assert not trials.start_has_margin('inspect', margins)


def test_start_must_be_far_enough_even_if_misaligned(arm):
    margins = inspect_margins(arm, 0.40, yaw=0.35, lateral=0.15)
    assert not trials.start_has_margin('inspect', margins)


def test_start_with_the_sign_near_the_image_center_is_rejected(arm):
    margins = inspect_margins(arm, 0.65, yaw=0.35)
    margins['sign_offset'] = 0.1
    assert not trials.start_has_margin('inspect', margins)


def test_start_with_the_sign_out_of_view_has_margin(arm):
    margins = inspect_margins(arm, 0.65, yaw=0.35, lateral=0.15)
    margins['sign_offset'] = None
    assert trials.start_has_margin('inspect', margins)


def test_touch_start_margin(arm):
    target = layout.touch_targets()[0]
    # The start poses are reference-point poses; the beak is what must be far from the hole.
    near = arm.tip_pose_from_beak(geometry.touch_goal_beak_pose(target, 0.03))
    far = arm.tip_pose_from_beak(geometry.touch_goal_beak_pose(target, 0.16))
    far[:3, 3] += np.array([0.0, 0.06, 0.0])
    assert not trials.start_has_margin(
        'touch', trials.start_margins('touch', target, near, arm))
    assert trials.start_has_margin('touch', trials.start_margins('touch', target, far, arm))


def test_generated_approach_starts_have_margin_when_they_are_reachable(arm):
    rng = np.random.default_rng(5)
    for task, target in (('inspect', layout.inspect_targets()[2]),
                         ('touch', layout.touch_targets()[0])):
        found = 0
        for _ in range(60):
            tip = trials.approach_tip_pose(task, target, rng, arm)
            margins = trials.start_margins(task, target, tip, arm)
            found += trials.start_has_margin(task, margins)
        assert found > 0


def test_still_inspect_progress_has_angle_values(arm):
    target = layout.inspect_targets()[0]
    scorer = TrialScorer('inspect', target)
    camera = geometry.inspect_goal_pose(target, 0.3)
    scorer.add(camera, camera @ arm.tool_from_camera, 0.0)
    assert 'start_angle_rad' in scorer.progress_values()


def test_jsonable_handles_numpy_and_nan():
    data = {'a': np.float64(1.5), 'b': (1, np.int64(2)), 'c': float('nan')}
    assert json.dumps(jsonable(data)) == '{"a": 1.5, "b": [1, 2], "c": null}'


def test_task_record_writes_events_and_images(tmp_path):
    record = TaskRecord(tmp_path / 'task')
    record.event('answer', {'step': 1})
    path = record.save_image(np.zeros((8, 8, 3), dtype=np.uint8), 'step_000')
    record.close()
    lines = (tmp_path / 'task' / 'events.jsonl').read_text().splitlines()
    assert json.loads(lines[0])['event'] == 'answer'
    assert path.endswith('step_000.jpg')


def test_task_record_keeps_running_when_an_event_cannot_be_written(tmp_path):
    record = TaskRecord(tmp_path / 'task')
    record.event('bad', {'x': float('nan')})
    record.event('later', {})  # must not raise
    record.close()


def test_cosine_of_parallel_opposite_and_zero_vectors():
    from reseq_arm_autonomy.offline_stats import cosine

    assert cosine(np.array([1.0, 0, 0]), np.array([2.0, 0, 0])) == pytest.approx(1.0)
    assert cosine(np.array([1.0, 0, 0]), np.array([-1.0, 0, 0])) == pytest.approx(-1.0)
    assert cosine(np.array([1.0, 0, 0]), np.array([0.0, 1, 0])) == pytest.approx(0.0)
    assert cosine(np.zeros(3), np.array([1.0, 0, 0])) is None


def test_offline_summary_counts_errors_and_positive_cosines():
    from reseq_arm_autonomy.offline_stats import summarize

    results = [
        {'answers': [{'setting': ['a', 'b'], 'cosine_translation': 0.5, 'latency_s': 1.0}]},
        {'answers': [{'setting': ['a', 'b'], 'cosine_translation': -0.1, 'latency_s': 3.0}]},
        {'answers': [{'setting': ['a', 'b'], 'error': 'down'}]},
    ]
    entry = summarize(results)['a/b']
    assert entry['n'] == 2 and entry['errors'] == 1
    assert entry['mean_cosine'] == pytest.approx(0.2)
    assert entry['share_positive'] == 0.5
    assert entry['mean_latency_s'] == 2.0


def test_touch_robot_starts_closer_to_the_wall_than_for_inspect():
    touch = trials.make_trials('touch', 20, 3, 'approach')
    inspect = trials.make_trials('inspect', 20, 3, 'approach')
    for trial in touch:
        assert abs(trial.robot_x - trials.TOUCH_ROBOT_X_M) <= trials.SPAWN_X_M
    for trial in inspect:
        assert abs(trial.robot_x) <= trials.SPAWN_X_M


def test_touch_goal_beak_is_nose_up_and_on_the_hole():
    touch = layout.touch_targets()[0]
    pose = geometry.touch_goal_beak_pose(touch, 0.0)
    forward = pose[:3, 0]
    assert forward[2] == pytest.approx(math.sin(geometry.TOUCH_BEAK_PITCH_UP_RAD))
    assert pose[:3, 3] == pytest.approx(touch.position)


def test_touch_goal_roll_turns_the_tool_about_its_axis_only():
    touch = layout.touch_targets()[0]
    level = geometry.touch_goal_beak_pose(touch, 0.0, roll_rad=0.0)
    rolled = geometry.touch_goal_beak_pose(touch, 0.0, roll_rad=math.pi / 2)
    assert rolled[:3, 0] == pytest.approx(level[:3, 0])
    assert rolled[:3, 3] == pytest.approx(level[:3, 3])
    assert rolled[:3, 1] == pytest.approx(level[:3, 2])
