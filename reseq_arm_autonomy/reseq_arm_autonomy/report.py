"""Failure causes and success measures for trial results. Pure python, no ROS.

A result is the dictionary that arm_eval writes for a trial. The causes are counted by
simple rules on the numbers, so they are reproducible. What the numbers cannot tell
(Gazebo rendering problems, the wrong target) needs a look at the saved frames.
"""

EXECUTOR_REASONS = (
    'ik_failed', 'joint_limit', 'joint_jump', 'outside_workspace', 'move_not_finite')

# Names used in the results table, in the order they are checked.
CAUSES = (
    'executor_limits',   # no joint solution, joint limit, jump, workspace, arm stuck
    'model_unavailable',  # no answer, late answer, unreadable answer
    'stopped_early',     # the model said done but the goal was not reached
    'lost_target',       # Inspect: the sign was not in the central part of the view
    'moved_away',        # the end is farther from the goal than the start (wrong direction)
    'overshoot_or_offset',  # Touch: close, but not inside the hole
    'timeout_no_progress',  # time or step limit with little progress
)

NO_PROGRESS = 0.2


def failure_cause(task, result):
    """One cause for a trial that did not succeed, or None when it succeeded."""
    if result['success']:
        return None
    reason = result.get('end_reason', '')
    if any(name in reason for name in EXECUTOR_REASONS) or 'arm_stuck' in reason:
        return 'executor_limits'
    if 'step_timeout' in reason or 'joint_states_stale' in reason:
        return 'executor_limits'
    if 'model_' in reason:
        return 'model_unavailable'
    if 'policy_done' in reason:
        return 'stopped_early'
    return progress_cause(task, result)


def progress_cause(task, result):
    last = result.get('last') or {}
    values = result.get('progress') or {}
    start = values.get('start_distance_m')
    end = values.get('end_distance_m')
    if task == 'inspect' and not last.get('centered'):
        return 'lost_target'
    if start is not None and end is not None and end > start + 0.02:
        return 'moved_away'
    progress = result.get('progress_distance')
    if task == 'touch' and progress is not None and progress >= NO_PROGRESS:
        return 'overshoot_or_offset'
    return 'timeout_no_progress'


def count_causes(task, results):
    counts = {}
    for result in results:
        cause = failure_cause(task, result)
        if cause is not None:
            counts[cause] = counts.get(cause, 0) + 1
    return counts


def mean_of(values):
    values = [value for value in values if value is not None]
    if not values:
        return None
    return sum(values) / len(values)


def summarize_run(task, results):
    """The numbers for one row of the results table."""
    count = len(results)
    return {
        'trials': count,
        'successes': sum(1 for r in results if r['success']),
        'ever_held': sum(1 for r in results if r.get('ever_held')),
        'ever_inside': sum(1 for r in results if r.get('ever_inside')),
        'mean_progress_distance': mean_of(r.get('progress_distance') for r in results),
        'mean_progress_angle': mean_of(r.get('progress_angle') for r in results),
        'mean_steps': mean_of(r.get('steps') for r in results),
        'mean_model_latency_s': mean_of(r.get('mean_model_latency_s') for r in results),
        'max_model_latency_s': max(
            (r.get('max_model_latency_s') or 0.0 for r in results), default=0.0),
        'rejected_moves': sum(r.get('rejected_moves', 0) for r in results),
        'reject_reasons': count_reasons(results),
        'causes': count_causes(task, results),
    }


def count_reasons(results):
    counts = {}
    for result in results:
        for reason, number in (result.get('reject_reasons') or {}).items():
            counts[reason] = counts.get(reason, 0) + number
    return counts
