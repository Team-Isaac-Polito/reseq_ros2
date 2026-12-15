"""Record expert episodes for fine-tuning, one world variant at a time.

The scripted expert solves the task from randomized approach starts (like arm_eval), with
random recovery pushes. Every trial is scored with Gazebo ground truth; only successful
episodes are saved (see episodes.py). The sim must already be running.

Usage: arm_generate --task inspect --episodes 30 --batch v00 --variant dexterity_v00 --seed 1

With --drive smolvla --url http://127.0.0.1:PORT the model drives and the expert only labels
(DAgger); --keep-failures then also keeps episodes that did not succeed, since the states
the model reaches are the point.
"""

import argparse
import json
import shutil
import threading
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor

from . import episodes
from . import trials as trial_tools
from .client import call
from .core import INSTRUCTIONS
from .evaluate import DescriptionNode, run_trial, wait_for_arm
from .ground_truth import GroundTruth
from .parameters import DEFAULTS

# The expert needs about 15 to 30 steps; pushes cost a few more.
MAX_STEPS = 45
TASK_TIMEOUT_S = 300.0


def trial_args(args, stow):
    """The settings that evaluate.run_trial reads, for the expert with pushes."""
    model = 'expert'
    if args.drive == 'smolvla':
        model = 'dagger'
    return argparse.Namespace(
        task=args.task, model=model, timeout=TASK_TIMEOUT_S, max_steps=MAX_STEPS,
        url=args.url, stow=stow, perturb_prob=args.perturb_prob, perturb_steps=args.perturb_steps)


def task_folder(task_id):
    base = Path(DEFAULTS['record_directory']).expanduser()
    return base / 'tasks' / task_id


def episode_meta(args, trial, result):
    return {
        'task': args.task, 'instruction': INSTRUCTIONS[args.task], 'target': trial.target,
        'variant': args.variant, 'batch': args.batch, 'trial_index': trial.index,
        'trial_seed': trial.seed, 'robot': result['robot'],
        'start_margins': result['start_margins'], 'rejected_moves': result['rejected_moves'],
        'sim_elapsed_s': result['sim_elapsed_s'], 'perturb_prob': args.perturb_prob,
        'driver': args.drive, 'success': result['success'],
    }


def try_save(args, trial, result, batch_dir):
    """Save the episode of a finished trial. Returns the reason it was dropped, or ''."""
    if not result['success'] and not args.keep_failures:
        return 'not_successful'
    folder = task_folder(result['task_id'])
    events = episodes.read_events(folder)
    steps = episodes.steps_from_events(
        events, DEFAULTS['max_step_translation_m'], DEFAULTS['max_step_rotation_rad'])
    if len(steps) < 2:
        return 'too_few_steps'
    # An expert episode must end with the done label. A DAgger episode (keep_failures) may end
    # without it, for example when the model jams the beak off centre: those states still
    # carry the expert's corrective moves, which is what DAgger is for.
    if result['success'] and steps[-1].action[6] != 1.0 and not args.keep_failures:
        return 'no_done_step'
    name = f'{args.task}_{args.batch}_{trial.index:04d}'
    episodes.save_episode(batch_dir / name, folder, steps, episode_meta(args, trial, result))
    return ''


def run_attempt(args, trial, arm, truth, batch_dir, scratch, stow):
    """One expert trial. Returns (log line, saved)."""
    started = time.monotonic()
    try:
        result = run_trial(trial_args(args, stow), trial, arm, truth, scratch)
    except Exception as exc:  # noqa: BLE001 - one bad trial must not end the batch
        call('stop')
        return {'index': trial.index, 'saved': False, 'dropped': f'error: {exc}'}, False
    dropped = try_save(args, trial, result, batch_dir)
    shutil.rmtree(task_folder(result['task_id']), ignore_errors=True)
    shutil.rmtree(scratch, ignore_errors=True)
    line = {
        'index': trial.index, 'saved': dropped == '', 'dropped': dropped,
        'end_reason': result['end_reason'], 'steps': result['steps'],
        'rejected_moves': result['rejected_moves'], 'wall_s': round(time.monotonic() - started, 1),
        'sim_elapsed_s': result['sim_elapsed_s'],
    }
    return line, dropped == ''


def generate(args, arm, truth):
    batch_dir = Path(args.buffer).expanduser() / args.batch
    batch_dir.mkdir(parents=True, exist_ok=True)
    scratch = batch_dir / '_scratch'
    log = (batch_dir / f'attempts_{args.task}.jsonl').open('a')
    trials = trial_tools.make_trials(args.task, args.attempts, args.seed, 'approach')
    saved = 0
    stow = False
    for trial in trials:
        if saved >= args.episodes:
            break
        line, ok = run_attempt(args, trial, arm, truth, batch_dir, scratch, stow)
        # A failed trial can leave the arm in a pose it cannot leave; stow it first next time.
        # A Touch trial ends with the beak pressed on the panel, so Touch always stows first
        # (the robot is moved to the next start with the arm still out, and gets stuck).
        stow = not ok or args.task == 'touch'
        saved += int(ok)
        log.write(json.dumps(line) + '\n')
        log.flush()
        print(f'{args.task} attempt {trial.index} saved {saved}/{args.episodes} {line}',
              flush=True)
    log.close()
    return saved


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', choices=['inspect', 'touch'], required=True)
    parser.add_argument('--episodes', type=int, default=30, help='successful episodes wanted')
    parser.add_argument('--attempts', type=int, default=60, help='most trials to run')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--batch', required=True, help='folder name inside the buffer')
    parser.add_argument('--variant', default='dexterity', help='world variant, for the meta')
    parser.add_argument('--world', default='dexterity', help='Gazebo world name (not a file)')
    parser.add_argument('--buffer', default='~/arm_buffer')
    parser.add_argument('--drive', choices=['expert', 'smolvla'], default='expert')
    parser.add_argument('--url', default='', help='SmolVLA server, for --drive smolvla')
    parser.add_argument('--keep-failures', action='store_true')
    parser.add_argument('--perturb-prob', type=float, default=0.2)
    parser.add_argument('--perturb-steps', type=int, default=10)
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = DescriptionNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    truth = GroundTruth(args.world)
    try:
        arm = wait_for_arm(node)
        truth.wait_ready()
        saved = generate(args, arm, truth)
        print(f'done: {saved} episodes saved')
    except KeyboardInterrupt:
        print('stopped')
    finally:
        try:
            call('stop')
        except Exception as exc:  # noqa: BLE001 - stop is best effort here
            print(f'could not stop the arm: {exc}')
        executor.shutdown()
        truth.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
