"""Offline check of a model: does its first move point toward the true goal?

For each trial the arm is put on the approach start, one wrist image and the tool pose
are taken, and the model is asked for one move per setting. The move is compared with
the move of the scripted expert (cosine of the translation vectors, in the tool frame).
Nothing moves after the start pose, so this is a fast test of the model and its input
format, before any closed loop trial.

Usage: arm_offline --task inspect --model lap --url ws://127.0.0.1:8000 --trials 10
"""

import argparse
import base64
import io
import json
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from PIL import Image
from rclpy.executors import SingleThreadedExecutor

from . import core, layout
from . import trials as trial_tools
from .client import call
from .evaluate import (
    SETTLE_AFTER_SPAWN_S,
    DescriptionNode,
    start_joints,
    stow_arm,
    wait_for_arm,
    wait_idle,
)
from .ground_truth import GroundTruth
from .moves import relative_move
from .offline_stats import cosine, summarize
from .parameters import DEFAULTS
from .policies import PolicyError, make_policy
from .scoring import jsonable

# Settings tried for LAP: image variant, orientation mapping, frame description.
LAP_SETTINGS = (
    ('wrist_both', 'droid', 'robot base frame'),
    ('wrist_as_external', 'droid', 'robot base frame'),
    ('wrist_slot_only', 'droid', 'robot base frame'),
    ('wrist_both', 'tool', 'robot base frame'),
    ('wrist_both', 'droid', 'end effector frame'),
)


def snapshot_image():
    reply = call('snapshot')
    data = base64.b64decode(reply['jpeg_base64'])
    return np.asarray(Image.open(io.BytesIO(data)).convert('RGB'))


def settings_for(args):
    if args.model != 'lap':
        return [('', '', '')]
    return list(LAP_SETTINGS)


def policy_for(args, setting):
    arguments = {'url': args.url}
    if args.model == 'lap':
        arguments['image_variant'], arguments['orientation'], arguments['frame'] = setting
    return make_policy(
        args.model, arguments, args.model_timeout, DEFAULTS['chunk_rows_executed'])


def ask(policy, image, tip, instruction, q, expert):
    started = time.monotonic()
    try:
        move, info = policy.decide(image, tip, instruction, q)
    except PolicyError as exc:
        return {'error': str(exc)}
    return {
        'latency_s': round(time.monotonic() - started, 3),
        'translation_m': move.translation.tolist(), 'rotation_rad': move.rotation.tolist(),
        'done': move.done, 'cosine_translation': cosine(move.translation, expert.translation),
        'cosine_rotation': cosine(move.rotation, expert.rotation), 'info': info}


def run_trial(args, trial, arm, truth, folder):
    target = layout.find_target(trial.target)
    rng = np.random.default_rng(trial.seed)
    stow_arm()
    truth.set_robot_pose(trial.robot_x, trial.robot_y, trial.robot_yaw)
    time.sleep(SETTLE_AFTER_SPAWN_S)
    joints, _ = start_joints(arm, truth, trial, target, rng)
    call('goto_joints', {'q': [float(v) for v in joints]})
    wait_idle()
    time.sleep(1.0)
    state = call('get_eef')
    tip = np.array(state['tip'])
    q = np.array(state['q'])
    goal = np.linalg.inv(truth.arm_base_pose()) @ trial_tools.goal_tip_in_world(
        trial.task, target, arm)
    expert = relative_move(tip, goal)
    image = snapshot_image()
    Image.fromarray(image).save(folder / f'trial_{trial.index:02d}.jpg')
    instruction = core.INSTRUCTIONS[trial.task]
    answers = []
    for setting in settings_for(args):
        policy = policy_for(args, setting)
        answer = ask(policy, image, tip, instruction, q, expert)
        answer['setting'] = list(setting)
        answers.append(answer)
        print(trial.index, setting, answer.get('cosine_translation'), answer.get('error'),
              flush=True)
    return {'index': trial.index, 'target': trial.target,
            'expert_translation_m': expert.translation.tolist(),
            'expert_rotation_rad': expert.rotation.tolist(), 'answers': answers}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', choices=['inspect', 'touch'], required=True)
    parser.add_argument('--model', choices=['lap', 'vlm'], required=True)
    parser.add_argument('--url', required=True)
    parser.add_argument('--trials', type=int, default=10)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--model-timeout', type=float, default=60.0)
    parser.add_argument('--world', default='dexterity')
    parser.add_argument('--output', default='~/.local/state/reseq/arm/offline')
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = DescriptionNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    truth = GroundTruth(args.world)
    stamp = f'{datetime.now():%Y%m%d-%H%M%S}-{args.model}-{args.task}'
    folder = Path(args.output).expanduser() / stamp
    folder.mkdir(parents=True, exist_ok=True)
    results = []
    try:
        arm = wait_for_arm(node)
        truth.wait_ready()
        for trial in trial_tools.make_trials(args.task, args.trials, args.seed, 'approach'):
            results.append(run_trial(args, trial, arm, truth, folder))
    finally:
        summary = summarize(results)
        (folder / 'offline.json').write_text(
            json.dumps(jsonable({'args': vars(args), 'summary': summary, 'results': results}),
                       indent=2))
        print(json.dumps(jsonable(summary), indent=2))
        print('results:', folder)
        call('stop')


if __name__ == '__main__':
    main()
