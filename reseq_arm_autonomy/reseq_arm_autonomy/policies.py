"""The policies the manager can ask for a move. Each has decide(image, tip_pose, instruction, q).

decide returns (Move, info). It raises PolicyError for a bad or missing answer; the
manager then stops the arm and counts a rejected step. It runs on a worker thread.
"""

import base64
import io
import json
import time
import urllib.error
import urllib.request

import numpy as np

from . import lap_format, model_inputs, pi05_format, vlm_format, wire
from .experts import (
    EXPERT_TOLERANCE,
    TOUCH_EXPERT_TOLERANCE,
    expert_move,
    perturbation_move,
    random_move,
    still_move,
)


class PolicyError(Exception):
    """The model server failed, answered too slowly, or answered nonsense."""


class StillPolicy:
    name = 'still'

    def decide(self, image, tip_pose, instruction, q):
        return still_move(), {}


class RandomPolicy:
    """Random moves of the largest allowed size. Same step limits as the models."""

    name = 'random'

    def __init__(self, seed, translation_m, rotation_rad):
        self.rng = np.random.default_rng(seed)
        self.translation_m = translation_m
        self.rotation_rad = rotation_rad

    def decide(self, image, tip_pose, instruction, q):
        return random_move(self.rng, self.translation_m, self.rotation_rad), {}


class ExpertPolicy:
    """Scripted expert that knows the true goal tip pose (4x4, arm_base_link).

    With perturb_prob above 0 it sometimes executes a random push instead of its own
    move (only in the first perturb_steps calls, never on the done answer). The info
    always holds the expert's own move, which is the label for data recording.
    """

    name = 'expert'

    def __init__(self, goal_tip, perturb_prob=0.0, perturb_steps=10, seed=0,
                 step_limits=(0.02, 0.10), tolerance=EXPERT_TOLERANCE, beak_in_tip=None):
        self.goal_tip = np.asarray(goal_tip, dtype=float)
        self.tolerance = tolerance
        self.beak_in_tip = beak_in_tip
        self.perturb_prob = perturb_prob
        self.perturb_steps = perturb_steps
        self.step_limits = step_limits
        self.rng = np.random.default_rng(seed)
        self.calls = 0

    def decide(self, image, tip_pose, instruction, q):
        expert = expert_move(tip_pose, self.goal_tip, self.tolerance, self.beak_in_tip)
        move = expert
        perturbed = False
        if self._push_now(expert):
            move = perturbation_move(self.rng, *self.step_limits)
            perturbed = True
        self.calls += 1
        info = {
            'perturbed': perturbed,
            'expert_translation': [float(v) for v in expert.translation],
            'expert_rotation': [float(v) for v in expert.rotation],
            'expert_done': bool(expert.done),
        }
        return move, info

    def _push_now(self, expert):
        if expert.done or self.calls >= self.perturb_steps:
            return False
        return bool(self.rng.random() < self.perturb_prob)


class LapPolicy:
    """LAP-3B behind an openpi websocket server."""

    name = 'lap'

    def __init__(self, url, timeout_s, image_variant='wrist_both', orientation='droid',
                 frame='robot base frame', rows_executed=4):
        self.url = url
        self.timeout_s = timeout_s
        self.image_variant = image_variant
        self.orientation = orientation
        self.frame = frame
        self.rows_executed = rows_executed
        self.socket = None

    def _connect(self):
        from websockets.sync.client import connect

        self.socket = connect(self.url, open_timeout=self.timeout_s, compression=None,
                              max_size=None)
        # The server sends its metadata first.
        self.socket.recv(timeout=self.timeout_s)

    def close(self):
        if self.socket is not None:
            self.socket.close()
        self.socket = None

    def make_request(self, image, tip_pose, instruction):
        return lap_format.build_request(
            image, tip_pose, instruction, self.image_variant, self.orientation, self.frame)

    def read_response(self, response, tip_pose):
        return lap_format.parse_response(
            response, tip_pose, self.orientation, self.rows_executed, self.frame)

    def decide(self, image, tip_pose, instruction, q):
        request = self.make_request(image, tip_pose, instruction)
        try:
            if self.socket is None:
                self._connect()
            self.socket.send(wire.packb(request))
            reply = self.socket.recv(timeout=self.timeout_s)
        except Exception as exc:
            self.close()
            raise PolicyError(f'LAP server: {exc}') from exc
        if isinstance(reply, str):
            self.close()
            raise PolicyError(f'LAP server error: {reply[:300]}')
        response = wire.unpackb(reply)
        try:
            move = self.read_response(response, tip_pose)
        except ValueError as exc:
            raise PolicyError(str(exc)) from exc
        info = {'reasoning': str(response.get('reasoning', ''))}
        timing = response.get('server_timing', {})
        info['server_infer_ms'] = float(timing.get('infer_ms', 0.0))
        return move, info


class Pi05Policy(LapPolicy):
    """pi05_droid behind an openpi websocket server (see pi05_format for the mapping)."""

    name = 'pi05'

    def make_request(self, image, tip_pose, instruction):
        return pi05_format.build_request(image, instruction)

    def read_response(self, response, tip_pose):
        return pi05_format.parse_response(response, tip_pose, self.rows_executed)


def jpeg_data_url(image):
    from PIL import Image

    buffer = io.BytesIO()
    Image.fromarray(image).save(buffer, format='JPEG', quality=85)
    return 'data:image/jpeg;base64,' + base64.b64encode(buffer.getvalue()).decode()


class VlmPolicy:
    """A VLM behind an OpenAI compatible chat endpoint (vLLM serves one)."""

    name = 'vlm'

    def __init__(self, url, model, timeout_s):
        self.url = url.rstrip('/') + '/v1/chat/completions'
        self.model = model
        self.timeout_s = timeout_s

    def decide(self, image, tip_pose, instruction, q):
        prompt = vlm_format.build_prompt(instruction, tip_pose)
        body = {
            'model': self.model,
            'temperature': 0.0,
            'max_tokens': 120,
            'messages': [{
                'role': 'user',
                'content': [
                    {'type': 'image_url', 'image_url': {'url': jpeg_data_url(image)}},
                    {'type': 'text', 'text': prompt},
                ],
            }],
        }
        request = urllib.request.Request(
            self.url, data=json.dumps(body).encode(),
            headers={'Content-Type': 'application/json'})
        started = time.monotonic()
        try:
            with urllib.request.urlopen(request, timeout=self.timeout_s) as response:
                reply = json.load(response)
            text = reply['choices'][0]['message']['content']
        except (urllib.error.URLError, OSError, KeyError, IndexError, ValueError) as exc:
            raise PolicyError(f'VLM server: {exc}') from exc
        try:
            move = vlm_format.parse_answer(text)
        except ValueError as exc:
            raise PolicyError(f'{exc}; answer was {text[:200]!r}') from exc
        return move, {'reasoning': text, 'server_infer_ms': (time.monotonic() - started) * 1000}


class SmolvlaPolicy:
    """The fine-tuned SmolVLA behind an HTTP server on the HPC (see finetune/smolvla_server.py)."""

    name = 'smolvla'

    def __init__(self, url, timeout_s):
        self.url = url.rstrip('/') + '/act'
        self.timeout_s = timeout_s

    def close(self):
        """Nothing to close: every call is a new HTTP request."""

    def decide(self, image, tip_pose, instruction, q):
        body = model_inputs.build_request(image, tip_pose, q, instruction)
        request = urllib.request.Request(
            self.url, data=json.dumps(body).encode(),
            headers={'Content-Type': 'application/json'})
        started = time.monotonic()
        try:
            with urllib.request.urlopen(request, timeout=self.timeout_s) as response:
                reply = json.load(response)
        except (urllib.error.URLError, OSError, ValueError) as exc:
            raise PolicyError(f'SmolVLA server: {exc}') from exc
        try:
            move = model_inputs.parse_response(reply)
        except ValueError as exc:
            raise PolicyError(str(exc)) from exc
        return move, {'server_infer_ms': (time.monotonic() - started) * 1000}


class DaggerPolicy:
    """The learner drives; the expert only labels (DAgger).

    The model's move is executed, so the arm visits the states the model reaches. The
    expert's move for the same state goes into the info (the training label). When the
    expert says done, the task ends. A model that says done too early is ignored: the
    expert's move is executed instead, to keep collecting labels.
    """

    name = 'dagger'

    def __init__(self, goal_tip, learner, tolerance=EXPERT_TOLERANCE, beak_in_tip=None):
        self.goal_tip = np.asarray(goal_tip, dtype=float)
        self.learner = learner
        self.tolerance = tolerance
        self.beak_in_tip = beak_in_tip

    def close(self):
        self.learner.close()

    def decide(self, image, tip_pose, instruction, q):
        expert = expert_move(tip_pose, self.goal_tip, self.tolerance, self.beak_in_tip)
        move, _ = self.learner.decide(image, tip_pose, instruction, q)
        executed = move
        if expert.done or move.done:
            executed = expert
        info = {
            'perturbed': False,
            'model_done': bool(move.done),
            'expert_translation': [float(v) for v in expert.translation],
            'expert_rotation': [float(v) for v in expert.rotation],
            'expert_done': bool(expert.done),
        }
        return executed, info


def make_policy(name, arguments, timeout_s, rows_executed, step_limits=(0.02, 0.10)):
    """Create the policy for a task. arguments comes from the task request."""
    if name == 'still':
        return StillPolicy()
    if name == 'random':
        return RandomPolicy(arguments.get('seed', 0), *step_limits)
    tolerance = EXPERT_TOLERANCE
    beak_in_tip = None
    if arguments.get('task') == 'touch':
        tolerance = TOUCH_EXPERT_TOLERANCE
        if arguments.get('beak_in_tip') is not None:
            beak_in_tip = np.asarray(arguments['beak_in_tip'], dtype=float)
    if name == 'expert':
        return ExpertPolicy(
            arguments['goal_tip'], arguments.get('perturb_prob', 0.0),
            arguments.get('perturb_steps', 10), arguments.get('seed', 0), step_limits,
            tolerance, beak_in_tip)
    if name == 'lap':
        return LapPolicy(
            arguments['url'], timeout_s, arguments.get('image_variant', 'wrist_both'),
            arguments.get('orientation', 'droid'),
            arguments.get('frame', 'robot base frame'), rows_executed)
    if name == 'pi05':
        return Pi05Policy(arguments['url'], timeout_s, rows_executed=rows_executed)
    if name == 'vlm':
        return VlmPolicy(arguments['url'], arguments.get('vlm_model', 'qwen3-vl-8b'), timeout_s)
    if name == 'smolvla':
        return SmolvlaPolicy(arguments['url'], timeout_s)
    if name == 'dagger':
        learner = SmolvlaPolicy(arguments['url'], timeout_s)
        return DaggerPolicy(arguments['goal_tip'], learner, tolerance, beak_in_tip)
    raise ValueError(
        f'Unknown model {name}; use still, random, expert, lap, pi05, vlm, smolvla or dagger')

