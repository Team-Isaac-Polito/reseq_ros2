"""Run trials of an arm task and score them with Gazebo ground truth.

Usage: ros2 run reseq_arm_autonomy arm_eval --task inspect --model expert --trials 10
"""

import argparse
import json
import shutil
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from . import kinematics, layout
from . import trials as trial_tools
from .arm_model import ArmModel
from .client import call
from .ground_truth import GroundTruth
from .scoring import TrialScorer, jsonable

SAMPLE_PERIOD_S = 0.2
# Sampling after the task ended, at least as long as the success hold time.
FINAL_HOLD_S = 2.6
POLL_PERIOD_S = 0.5
SETTLE_AFTER_SPAWN_S = 3.0
START_IK_TRIES = 200


class DescriptionNode(Node):
    """Reads the robot description once, to build the same arm model as the manager."""

    def __init__(self):
        super().__init__('arm_eval', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.arm = None
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self._callback, latched)

    def _callback(self, message):
        if self.arm is None:
            self.arm = ArmModel(message.data)


def wait_for_arm(node, timeout_s=30.0):
    deadline = time.monotonic() + timeout_s
    while node.arm is None and time.monotonic() < deadline:
        time.sleep(0.2)
    if node.arm is None:
        raise RuntimeError('No /robot_description received')
    return node.arm


def wait_for_task(task_id, timeout_s, sampler=None):
    """Poll a manager task until it ends. sampler() is called every SAMPLE_PERIOD_S."""
    deadline = time.monotonic() + timeout_s
    next_poll = 0.0
    view = None
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_poll:
            view = call('get_task', {'task_id': task_id})
            next_poll = now + POLL_PERIOD_S
            if view['status'] != 'running':
                return view
        if sampler is not None:
            sampler()
        time.sleep(SAMPLE_PERIOD_S)
    call('stop')
    return call('get_task', {'task_id': task_id})


def stow_arm():
    task = call('goto_joints', {})
    view = wait_for_task(task['task_id'], 90.0)
    if view['status'] != 'done':
        raise RuntimeError(f'Could not stow the arm: {view["status"]} {view["reason"]}')


def start_joints(arm, truth, trial, target, rng):
    """Joint angles for the approach start, found with IK, and the start margins.

    Tries random poses until one is reachable and, as reached, clearly outside the
    success region (see trials.start_has_margin).
    """
    base_in_world = truth.arm_base_pose()
    world_to_arm = np.linalg.inv(base_in_world)
    for _ in range(START_IK_TRIES):
        tip_world = trial_tools.approach_tip_pose(trial.task, target, rng, arm)
        wanted = trial_tools.start_margins(trial.task, target, tip_world, arm)
        if not trial_tools.start_has_margin(trial.task, wanted):
            continue
        q, reached = kinematics.solve_ik_multistart(
            arm.tip, world_to_arm @ tip_world, rng, trial_tools.NOMINAL_RAISED_Q)
        if not reached:
            continue
        got_world = base_in_world @ arm.tip.forward(q)
        margins = trial_tools.start_margins(trial.task, target, got_world, arm)
        if trial_tools.start_has_margin(trial.task, margins):
            return q, margins
    raise RuntimeError('No reachable start pose with margins found')


def policy_arguments(args, goal_tip, seed):
    arguments = {'task': args.task, 'model': args.model, 'timeout_s': args.timeout}
    if args.max_steps:
        arguments['max_steps'] = args.max_steps
    if args.model == 'expert':
        arguments['goal_tip'] = goal_tip.tolist()
    if args.model == 'random':
        arguments['seed'] = seed
    if args.model in ('lap', 'pi05', 'vlm'):
        arguments['url'] = args.url
    if args.model == 'lap':
        arguments['image_variant'] = args.image_variant
        arguments['orientation'] = args.orientation
        arguments['frame'] = args.frame
    return arguments


def collect_frames(task_id, folder):
    """Copy the first, middle and last wrist frames of the task record."""
    source = Path('~/.local/state/reseq/arm/tasks').expanduser() / task_id
    frames = sorted(source.glob('step_*.jpg'))
    if not frames:
        return []
    chosen = [frames[0], frames[len(frames) // 2], frames[-1]]
    saved = []
    folder.mkdir(parents=True, exist_ok=True)
    for frame in chosen:
        shutil.copy(frame, folder / frame.name)
        saved.append(frame.name)
    return saved


def run_trial(args, trial, arm, truth, output):
    target = layout.find_target(trial.target)
    rng = np.random.default_rng(trial.seed)
    stow_arm()
    truth.set_robot_pose(trial.robot_x, trial.robot_y, trial.robot_yaw)
    time.sleep(SETTLE_AFTER_SPAWN_S)
    margins = None
    if trial.start_mode == 'approach':
        joints, margins = start_joints(arm, truth, trial, target, rng)
        call('goto_joints', {'q': [float(v) for v in joints]})
        wait_idle()
    goal_tip = None
    if args.model == 'expert':
        goal_world = trial_tools.goal_tip_in_world(trial.task, target, arm)
        goal_tip = np.linalg.inv(truth.arm_base_pose()) @ goal_world
    scorer = TrialScorer(trial.task, target)

    def sample():
        camera, tip, sim_time = truth.camera_and_tip(arm)
        scorer.add(camera, tip, sim_time)

    sample()
    started = time.monotonic()
    task = call('start_policy_task', policy_arguments(args, goal_tip, trial.seed))
    view = wait_for_task(task['task_id'], args.timeout + 60.0, sample)
    call('stop')
    # The arm is still now. Sample long enough to show whether the goal holds at the end.
    for _ in range(int(FINAL_HOLD_S / SAMPLE_PERIOD_S)):
        time.sleep(SAMPLE_PERIOD_S)
        sample()
    return trial_result(
        args, trial, view, scorer, time.monotonic() - started, output, margins)


def wait_idle(timeout_s=90.0):
    """Wait until the manager has no active task (the start pose move finished)."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if call('get_state')['active_task'] is None:
            return
        time.sleep(0.5)
    raise RuntimeError('The start pose move did not finish')


def trial_result(args, trial, view, scorer, wall_s, output, margins):
    values = scorer.progress_values()
    stats = view['stats']
    folder = output / f'trial_{trial.index:02d}'
    frames = collect_frames(view['task_id'], folder)
    result = {
        'index': trial.index, 'model': args.model, 'task': trial.task,
        'target': trial.target, 'start_mode': trial.start_mode,
        'robot': [trial.robot_x, trial.robot_y, trial.robot_yaw],
        'success': scorer.sustained, 'ever_held': scorer.ever_held,
        'ever_inside': scorer.ever_inside, 'start_margins': margins,
        'end_reason': f'{view["status"]}: {view["reason"]}',
        'steps': stats['steps'], 'model_calls': stats['model_calls'],
        'rejected_moves': stats['rejected_moves'],
        'reject_reasons': stats['reject_reasons'],
        'mean_model_latency_s': stats['mean_model_latency_s'],
        'max_model_latency_s': stats['max_model_latency_s'],
        'sim_elapsed_s': view['elapsed_s'], 'wall_s': round(wall_s, 1),
        'best_distance_m': scorer.best_distance, 'best_angle_rad': scorer.best_angle,
        'progress': values, 'first': scorer.first, 'last': scorer.last,
        'progress_distance': trial_tools.progress(
            values.get('start_distance_m'), values.get('end_distance_m')),
        'progress_angle': trial_tools.progress(
            values.get('start_angle_rad'), values.get('end_angle_rad')),
        'task_id': view['task_id'], 'frames': frames,
    }
    return jsonable(result)


def print_result(result):
    flag = 'SUCCESS' if result['success'] else 'fail'
    print(f'trial {result["index"]:2d} {result["target"]:10} {flag:8} steps {result["steps"]:3d}'
          f' progress {result["progress_distance"]} end {result["end_reason"]}', flush=True)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task', choices=['inspect', 'touch'], required=True)
    parser.add_argument('--model', choices=['still', 'random', 'expert', 'lap', 'pi05', 'vlm'], required=True)
    parser.add_argument('--trials', type=int, default=10)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--skip', type=int, default=0, help='skip the first N planned trials')
    parser.add_argument('--start', choices=['approach', 'stowed'], default='approach')
    parser.add_argument('--world', default='dexterity')
    parser.add_argument('--timeout', type=float, default=240.0, help='per trial, sim seconds')
    parser.add_argument('--max-steps', type=int, default=0)
    parser.add_argument('--url', default='', help='model server URL (lap: ws://, vlm: http://)')
    parser.add_argument('--image-variant', default='wrist_both')
    parser.add_argument('--orientation', default='droid')
    parser.add_argument('--frame', default='robot base frame')
    parser.add_argument('--label', default='')
    parser.add_argument('--output', default='~/.local/state/reseq/arm/eval')
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = DescriptionNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    truth = GroundTruth(args.world)
    results = []
    stamp = f'{datetime.now():%Y%m%d-%H%M%S}-{args.model}-{args.task}-{args.start}'
    output = Path(args.output).expanduser() / (stamp + args.label)
    output.mkdir(parents=True, exist_ok=True)
    try:
        arm = wait_for_arm(node)
        truth.wait_ready()
        planned = trial_tools.make_trials(args.task, args.trials, args.seed, args.start)
        for trial in planned[args.skip:]:
            result = run_trial(args, trial, arm, truth, output)
            results.append(result)
            print_result(result)
            (output / 'results.json').write_text(json.dumps(
                {'args': vars(args), 'summary': trial_tools.summarize(results),
                 'results': results}, indent=2))
    except KeyboardInterrupt:
        print('stopped')
    except Exception as exc:  # noqa: BLE001 - keep partial results
        print(f'evaluation ended early: {exc}')
    finally:
        try:
            call('stop')
        except Exception as exc:  # noqa: BLE001 - stop is best effort here
            print(f'could not stop the arm: {exc}')
        executor.shutdown()
        truth.close()
        rclpy.try_shutdown()
    print(json.dumps(trial_tools.summarize(results), indent=2))
    print(f'results: {output}')


if __name__ == '__main__':
    main()
