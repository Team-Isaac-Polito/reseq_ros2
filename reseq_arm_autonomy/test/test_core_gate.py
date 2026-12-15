import pytest

from reseq_arm_autonomy.core import Stats, Tasks, finite
from reseq_arm_autonomy.gate import gate_reason, gated_velocity

CFG = {'joint_max_age_s': 1.0, 'camera_max_age_s': 3.0}


def test_second_task_cannot_start_while_one_runs():
    tasks = Tasks(clock=lambda: 1.0)
    tasks.start('policy', {}, 10)
    with pytest.raises(ValueError):
        tasks.start('goto_joints', {}, 10)


def test_old_generation_is_not_current_after_a_restart():
    tasks = Tasks(clock=lambda: 1.0)
    first = tasks.start('policy', {}, 10)
    generation = tasks.generation
    tasks.finish('cancelled', 'x')
    tasks.start('policy', {}, 10)
    assert not tasks.current(first.id, generation)


def test_task_expires_after_its_timeout():
    now = [0.0]
    tasks = Tasks(clock=lambda: now[0])
    tasks.start('policy', {}, 10)
    now[0] = 9.0
    assert not tasks.expired()
    now[0] = 11.0
    assert tasks.expired()


def test_timeout_must_be_in_range():
    tasks = Tasks(clock=lambda: 0.0)
    with pytest.raises(ValueError):
        tasks.start('policy', {}, 0.1)
    with pytest.raises(ValueError):
        tasks.start('policy', {}, float('nan'))


def test_finish_rejects_unknown_status():
    tasks = Tasks(clock=lambda: 0.0)
    tasks.start('policy', {}, 10)
    with pytest.raises(ValueError):
        tasks.finish('winning')


def test_elapsed_time_stops_when_the_task_ends():
    now = [1.0]
    tasks = Tasks(clock=lambda: now[0])
    task = tasks.start('policy', {}, 10)
    now[0] = 3.0
    tasks.finish('done', 'ok')
    now[0] = 50.0
    assert task.view(now[0])['elapsed_s'] == 2.0


def test_stats_count_consecutive_rejects_and_reset_on_a_step():
    stats = Stats()
    stats.add_reject('ik_failed')
    stats.add_reject('joint_jump')
    assert stats.consecutive_rejects == 2
    assert stats.view()['reject_reasons'] == {'ik_failed': 1, 'joint_jump': 1}
    stats.add_step()
    assert stats.consecutive_rejects == 0
    assert stats.rejected_moves == 2
    assert stats.view()['mean_model_latency_s'] is None


@pytest.mark.parametrize('value', [float('nan'), float('inf'), True])
def test_finite_rejects_bad_numbers(value):
    with pytest.raises(ValueError):
        finite(value, 'x')


def open_gate(**changes):
    values = {
        'task_active': True, 'joint_received': 10.0, 'camera_received': 10.0, 'now': 10.5,
        'cfg': CFG, 'needs_camera': True, 'other_publishers': 0, 'joystick_active': False}
    values.update(changes)
    return gate_reason(**values)


def test_gate_is_open_for_a_healthy_task():
    assert open_gate() == 'open'


def test_gate_is_idle_without_a_task():
    assert open_gate(task_active=False) == 'idle'


def test_gate_closes_for_another_command_source():
    assert open_gate(other_publishers=1) == 'another_arm_command_source'


def test_gate_closes_for_the_joystick():
    assert open_gate(joystick_active=True) == 'manual_override'


def test_gate_closes_for_stale_joint_states():
    assert open_gate(joint_received=5.0) == 'joint_states_stale'
    assert open_gate(joint_received=None) == 'joint_states_stale'


def test_gate_closes_for_a_stale_camera_only_when_needed():
    assert open_gate(camera_received=1.0) == 'camera_stale'
    assert open_gate(camera_received=1.0, needs_camera=False) == 'open'


def test_closed_gate_sends_zero():
    assert gated_velocity('camera_stale', [1.0], [0.0]) == [0.0]
    assert gated_velocity('open', [1.0], [0.0]) == [1.0]
