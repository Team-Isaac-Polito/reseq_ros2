import json

import numpy as np
from PIL import Image

from reseq_arm_autonomy import episodes


def make_event(frame, done=False, perturbed=False, translation=(0.05, 0.0, 0.0)):
    """An 'answer' event like the manager writes it."""
    pose = np.eye(4).flatten().tolist()
    executed = (0.0, 0.01, 0.0) if perturbed else translation
    return {'event': 'answer', 'wall_s': 0.0, 'data': {
        'step': 0, 'frame': frame, 'q': [0.1] * 6, 'tip_pose': pose,
        'translation_m': list(executed), 'rotation_rad': [0.0, 0.0, 0.0], 'done': done,
        'plan': 'ok', 'info': {
            'perturbed': perturbed, 'expert_translation': list(translation),
            'expert_rotation': [0.0, 0.3, 0.0], 'expert_done': done}}}


def write_task(folder, events):
    folder.mkdir()
    lines = [json.dumps({'event': 'task_started', 'wall_s': 0.0, 'data': {}})]
    for event in events:
        lines.append(json.dumps(event))
    (folder / 'events.jsonl').write_text('\n'.join(lines) + '\n')
    for event in events:
        name = event['data']['frame']
        image = np.full((480, 640, 3), 90, dtype=np.uint8)
        Image.fromarray(image).save(folder / (name + '.jpg'))


def test_action_is_clipped_to_the_step_limits():
    action = episodes.action_vector((0.2, 0.0, 0.0), (0.0, 1.0, 0.0), False, 0.02, 0.10)
    assert action.shape == (7,)
    assert np.isclose(np.linalg.norm(action[:3]), 0.02)
    assert np.isclose(np.linalg.norm(action[3:6]), 0.10)
    assert action[6] == 0.0


def test_done_flag_is_the_last_number():
    action = episodes.action_vector((0, 0, 0), (0, 0, 0), True, 0.02, 0.10)
    assert action[6] == 1.0
    assert not np.any(action[:6])


def test_steps_use_the_expert_move_as_label_and_mark_pushes(tmp_path):
    events = [make_event('step_000_call_001', perturbed=True),
              make_event('step_001_call_002'),
              make_event('step_002_call_003', done=True, translation=(0.0, 0.0, 0.0))]
    write_task(tmp_path / 'task', events)
    loaded = episodes.read_events(tmp_path / 'task')
    steps = episodes.steps_from_events(loaded, 0.02, 0.10)
    assert len(steps) == 3
    assert [step.perturbed for step in steps] == [True, False, False]
    # The label of a pushed step is still the expert move, not the push.
    assert np.isclose(steps[0].action[0], 0.02)
    assert np.isclose(steps[0].executed[1], 0.01)
    assert steps[2].action[6] == 1.0


def test_events_without_a_frame_are_skipped():
    event = make_event('x')
    event['data']['frame'] = None
    assert episodes.steps_from_events([event], 0.02, 0.10) == []


def test_save_and_load_round_trip(tmp_path):
    events = [make_event('step_000_call_001'), make_event('step_001_call_002', done=True)]
    write_task(tmp_path / 'task', events)
    steps = episodes.steps_from_events(
        episodes.read_events(tmp_path / 'task'), 0.02, 0.10)
    folder = tmp_path / 'ep_000'
    episodes.save_episode(folder, tmp_path / 'task', steps, {'task': 'inspect'})
    arrays, meta, images = episodes.load_episode(folder)
    assert arrays['joints'].shape == (2, 6)
    assert arrays['tip_pose'].shape == (2, 4, 4)
    assert arrays['action'].shape == (2, 7)
    assert meta['num_steps'] == 2
    assert meta['task'] == 'inspect'
    assert len(images) == 2
    assert Image.open(images[0]).size == episodes.IMAGE_SIZE
    assert not list(tmp_path.glob('*.tmp'))


def test_model_jpeg_has_the_model_size():
    import io

    image = np.zeros((480, 640, 3), dtype=np.uint8)
    data = episodes.encode_model_jpeg(image)
    assert Image.open(io.BytesIO(data)).size == episodes.IMAGE_SIZE
