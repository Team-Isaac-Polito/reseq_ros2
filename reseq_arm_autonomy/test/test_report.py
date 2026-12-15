import pytest

from reseq_arm_autonomy import report


def result(**changes):
    base = {
        'success': False, 'end_reason': 'max_steps: step limit reached',
        'last': {'centered': True, 'close': True, 'aligned': True, 'clear_view': True},
        'progress': {'start_distance_m': 0.4, 'end_distance_m': 0.4},
        'progress_distance': 0.0, 'steps': 10, 'rejected_moves': 0,
        'mean_model_latency_s': 1.0, 'max_model_latency_s': 2.0}
    base.update(changes)
    return base


def test_successful_trial_has_no_cause():
    assert report.failure_cause('inspect', result(success=True)) is None


@pytest.mark.parametrize('reason', [
    'failed: too_many_rejected_moves: ik_failed', 'failed: arm_stuck',
    'failed: step_timeout', 'failed: too_many_rejected_moves: joint_limit'])
def test_executor_problems(reason):
    assert report.failure_cause('touch', result(end_reason=reason)) == 'executor_limits'


def test_model_problems():
    assert report.failure_cause(
        'touch', result(end_reason='failed: model_timeout')) == 'model_unavailable'
    assert report.failure_cause(
        'touch', result(end_reason='failed: model_unavailable: x')) == 'model_unavailable'


def test_model_that_stops_too_early():
    assert report.failure_cause(
        'touch', result(end_reason='done: policy_done')) == 'stopped_early'


def test_inspect_with_the_sign_out_of_view_is_a_lost_target():
    last = {'centered': False, 'close': True, 'aligned': True, 'clear_view': True}
    assert report.failure_cause('inspect', result(last=last)) == 'lost_target'


def test_moving_away_from_the_goal():
    values = {'start_distance_m': 0.3, 'end_distance_m': 0.5}
    assert report.failure_cause('touch', result(progress=values)) == 'moved_away'


def test_touch_that_got_close_but_not_inside():
    assert report.failure_cause(
        'touch', result(progress_distance=0.7)) == 'overshoot_or_offset'


def test_no_progress_is_a_timeout():
    assert report.failure_cause('touch', result()) == 'timeout_no_progress'


def test_summary_counts_and_means():
    results = [
        result(success=True, ever_held=True, reject_reasons={'ik_failed': 2}), result(),
        result(end_reason='failed: arm_stuck', reject_reasons={'ik_failed': 1})]
    summary = report.summarize_run('inspect', results)
    assert summary['trials'] == 3
    assert summary['successes'] == 1
    assert summary['ever_held'] == 1
    assert summary['causes'] == {'timeout_no_progress': 1, 'executor_limits': 1}
    assert summary['mean_model_latency_s'] == pytest.approx(1.0)
    assert summary['max_model_latency_s'] == 2.0
    assert summary['reject_reasons'] == {'ik_failed': 3}


def test_means_ignore_missing_values():
    assert report.mean_of([1.0, None, 3.0]) == pytest.approx(2.0)
    assert report.mean_of([None]) is None
