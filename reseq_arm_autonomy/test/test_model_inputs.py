import base64
import io

import numpy as np
import pytest
from PIL import Image

from reseq_arm_autonomy import episodes, model_inputs


def test_state_has_joints_position_and_two_rotation_columns():
    pose = np.eye(4)
    pose[:3, 3] = [0.1, 0.2, 0.3]
    state = model_inputs.state_vector([1, 2, 3, 4, 5, 6], pose)
    assert state.shape == (model_inputs.STATE_DIM,)
    assert list(state[:6]) == [1, 2, 3, 4, 5, 6]
    assert list(state[6:9]) == [0.1, 0.2, 0.3]
    assert list(state[9:12]) == [1, 0, 0]
    assert list(state[12:15]) == [0, 1, 0]


def test_request_holds_a_model_sized_jpeg_and_the_task():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    request = model_inputs.build_request(image, np.eye(4), [0.0] * 6, 'touch the hole')
    jpeg = base64.b64decode(request['image'])
    assert Image.open(io.BytesIO(jpeg)).size == episodes.IMAGE_SIZE
    assert len(request['state']) == model_inputs.STATE_DIM
    assert request['task'] == 'touch the hole'


def test_response_becomes_a_move_with_done_flag():
    move = model_inputs.parse_response({'action': [0.01, 0, 0, 0, 0, 0.05, 0.1]})
    assert np.allclose(move.translation, [0.01, 0, 0])
    assert not move.done
    done = model_inputs.parse_response({'action': [0, 0, 0, 0, 0, 0, 0.9]})
    assert done.done


@pytest.mark.parametrize('bad', [
    {}, {'action': [0.0] * 6}, {'action': [float('nan')] + [0.0] * 6}, {'action': 'no'}])
def test_bad_responses_raise(bad):
    with pytest.raises(ValueError):
        model_inputs.parse_response(bad)
