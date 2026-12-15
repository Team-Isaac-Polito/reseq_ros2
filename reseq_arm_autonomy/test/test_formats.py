import numpy as np
import pytest

from reseq_arm_autonomy import lap_format, vlm_format, wire
from reseq_arm_autonomy.kinematics import rotation_about_axis, transform_from


def level_tip(yaw=0.0):
    return transform_from(rotation_about_axis([0, 0, 1], yaw), [0.3, 0.0, 0.5])


def image():
    return np.full((480, 640, 3), 100, dtype=np.uint8)


# ---- LAP ----

def test_resize_with_pad_keeps_the_aspect_ratio():
    out = lap_format.resize_with_pad(image())
    assert out.shape == (224, 224, 3)
    assert out[0, 0].sum() == 0  # black bar on top
    assert out[112, 112].sum() > 0


def test_request_has_the_keys_and_shapes_the_server_expects():
    request = lap_format.build_request(image(), level_tip(), 'look into the pipe')
    obs = request['observation']
    assert request['prompt'] == 'look into the pipe'
    assert obs['base_0_rgb'].shape == (224, 224, 3)
    assert obs['left_wrist_0_rgb'].shape == (224, 224, 3)
    assert obs['state'].shape == (10,)
    assert obs['cartesian_position'].shape == (9,)
    assert obs['state'][:3] == pytest.approx([0.3, 0.0, 0.5])
    assert 'frame_description' not in request


def test_image_variants():
    wrist_only = lap_format.build_request(image(), level_tip(), 'x', 'wrist_slot_only')
    assert wrist_only['observation']['base_0_rgb'].sum() == 0
    assert wrist_only['observation']['left_wrist_0_rgb'].sum() > 0
    external = lap_format.build_request(image(), level_tip(), 'x', 'wrist_as_external')
    assert 'left_wrist_0_rgb' not in external['observation']
    with pytest.raises(ValueError):
        lap_format.build_request(image(), level_tip(), 'x', 'nonsense')


def test_other_frame_is_sent_as_a_frame_description():
    request = lap_format.build_request(
        image(), level_tip(), 'x', frame='end effector frame')
    assert request['frame_description'] == 'end effector frame'


def test_droid_orientation_state_is_a_proper_rotation():
    request = lap_format.build_request(image(), level_tip(0.3), 'x', orientation='droid')
    rot6d = request['observation']['state'][3:9]
    first, second = rot6d[:3], rot6d[3:]
    assert np.linalg.norm(first) == pytest.approx(1.0)
    assert first @ second == pytest.approx(0.0, abs=1e-9)


def test_euler_round_trip():
    rotation = lap_format.euler_to_rotation([0.2, -0.3, 0.5])
    assert lap_format.euler_xyz(rotation) == pytest.approx([0.2, -0.3, 0.5])


def test_base_frame_translation_becomes_a_tool_frame_move():
    tip = level_tip(np.pi / 2)  # tool points along base +Y
    actions = np.array([[0.0, 0.05, 0.0, 0, 0, 0, 0.0]] * 4)
    move = lap_format.parse_response({'actions': actions}, tip, 'droid', 4)
    assert move.translation == pytest.approx([0.05, 0.0, 0.0], abs=1e-9)
    assert not move.done


def test_the_last_executed_row_is_used():
    actions = np.zeros((8, 7))
    actions[:, 0] = np.arange(1, 9) * 0.01
    move = lap_format.parse_response({'actions': actions}, level_tip(), 'tool', 3)
    assert move.translation[0] == pytest.approx(0.03)


def test_rotation_delta_is_mapped_to_the_tool_frame():
    # DROID z is our forward axis, so a DROID yaw is a roll of the tool about its own x.
    actions = np.zeros((1, 7))
    actions[0, 5] = 0.2
    move = lap_format.parse_response({'actions': actions}, level_tip(), 'droid', 1)
    assert move.rotation == pytest.approx([0.2, 0.0, 0.0], abs=1e-9)
    same = lap_format.parse_response({'actions': actions}, level_tip(), 'tool', 1)
    assert same.rotation == pytest.approx([0.0, 0.0, 0.2], abs=1e-9)


@pytest.mark.parametrize('response', [
    {}, {'actions': np.zeros((2, 3))}, {'actions': np.full((1, 7), np.nan)},
    {'actions': np.zeros((0, 7))}])
def test_bad_lap_answers_raise(response):
    with pytest.raises(ValueError):
        lap_format.parse_response(response, level_tip(), 'droid', 4)


# ---- VLM ----

def test_vlm_answer_becomes_a_move():
    move = vlm_format.parse_answer(
        'Sure: {"forward_cm": 3, "left_cm": -1.5, "up_cm": 2, "yaw_deg": 10, '
        '"pitch_deg": 5, "done": false}')
    assert move.translation == pytest.approx([0.03, -0.015, 0.02])
    # pitch up is a negative turn about the left axis, yaw left is positive about up
    assert move.rotation == pytest.approx(np.radians([0.0, -5.0, 10.0]))
    assert not move.done


def test_vlm_done_answer():
    assert vlm_format.parse_answer('{"done": true}').done


def test_missing_fields_default_to_zero():
    move = vlm_format.parse_answer('{"forward_cm": 2}')
    assert move.translation == pytest.approx([0.02, 0.0, 0.0])


@pytest.mark.parametrize('text', [
    'no json here', '{"forward_cm": "far"}', '{"forward_cm": NaN}', '{"done": "yes"}',
    '[1, 2]', '{"forward_cm": true}', '{broken'])
def test_bad_vlm_answers_raise(text):
    with pytest.raises(ValueError):
        vlm_format.parse_answer(text)


def test_prompt_contains_task_and_pose():
    text = vlm_format.build_prompt('Touch the hole', level_tip())
    assert 'Touch the hole' in text
    assert 'x=0.30 m' in text
    assert 'level' in text


def test_prompt_says_when_the_camera_is_tilted():
    tip = transform_from(rotation_about_axis([0, 1, 0], -0.5), [0.3, 0.0, 0.5])
    assert 'tilted up' in vlm_format.build_prompt('x', tip)


# ---- wire ----

def test_wire_round_trip_with_arrays_and_numpy_scalars():
    data = {'a': np.arange(6, dtype=np.float32).reshape(2, 3), 'b': np.float64(2.5),
            'c': 'text', 'd': {'e': np.zeros((2, 2), dtype=np.uint8)}}
    back = wire.unpackb(wire.packb(data))
    assert back['a'].dtype == np.float32 and back['a'].shape == (2, 3)
    assert back['b'] == 2.5
    assert back['d']['e'].shape == (2, 2)


def test_wire_rejects_object_arrays():
    with pytest.raises(ValueError):
        wire.packb({'x': np.array([object()], dtype=object)})


# ---- pi05_droid ----

def test_panda_forward_matches_the_known_ready_pose():
    from reseq_arm_autonomy import pi05_format

    q = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])
    assert pi05_format.panda_forward(q)[:3, 3] == pytest.approx([0.307, 0.0, 0.487], abs=0.005)


def test_panda_jacobian_matches_a_small_joint_move():
    from reseq_arm_autonomy import pi05_format

    q = pi05_format.VIRTUAL_Q
    dq = np.array([0.01, -0.01, 0.02, 0.01, 0.0, -0.01, 0.02])
    jacobian = pi05_format.panda_jacobian(q)
    moved = pi05_format.panda_forward(q + dq)[:3, 3] - pi05_format.panda_forward(q)[:3, 3]
    assert jacobian[:3] @ dq == pytest.approx(moved, abs=2e-3)


def test_pi05_request_has_the_droid_keys():
    from reseq_arm_autonomy import pi05_format

    request = pi05_format.build_request(image(), 'touch the hole')
    assert request['prompt'] == 'touch the hole'
    assert request['observation/wrist_image_left'].shape == (224, 224, 3)
    assert request['observation/exterior_image_1_left'].shape == (224, 224, 3)
    assert request['observation/joint_position'].shape == (7,)
    assert request['observation/gripper_position'].shape == (1,)


def test_pi05_rows_accumulate_joint_steps():
    from reseq_arm_autonomy import pi05_format

    velocity = np.zeros((15, 8))
    velocity[:, 0] = 0.5  # the first joint turns the whole arm about the base z axis
    rows = pi05_format.actions_to_rows(velocity)
    assert rows.shape == (15, 7)
    assert rows[1, 1] == pytest.approx(2.0 * rows[0, 1])
    assert abs(rows[0, 1]) > 0.005 and rows[0, 5] == pytest.approx(0.1, abs=1e-3)


def test_pi05_velocities_are_clipped():
    from reseq_arm_autonomy import pi05_format

    big = np.zeros((1, 8))
    big[0, 0] = 50.0
    one = np.zeros((1, 8))
    one[0, 0] = 1.0
    assert pi05_format.actions_to_rows(big) == pytest.approx(pi05_format.actions_to_rows(one))


@pytest.mark.parametrize('response', [{}, {'actions': np.zeros((2, 3))},
                                      {'actions': np.full((1, 8), np.nan)}])
def test_bad_pi05_answers_raise(response):
    from reseq_arm_autonomy import pi05_format

    with pytest.raises(ValueError):
        pi05_format.parse_response(response, level_tip(), 4)


def test_pi05_answer_becomes_a_tool_frame_move():
    from reseq_arm_autonomy import pi05_format

    velocity = np.zeros((15, 8))
    velocity[:, 0] = 0.5
    move = pi05_format.parse_response({'actions': velocity}, level_tip(), 4)
    assert np.all(np.isfinite(move.translation)) and not move.done
    assert np.linalg.norm(move.translation) > 0.01
