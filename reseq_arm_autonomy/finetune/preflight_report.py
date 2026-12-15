"""Print, per step of recorded expert trials, what the model would see and be asked to do.

For every answer of the trial: the state tip position (arm base frame, as sent to the model),
the action (translation, rotation, done), and the true distances from Gazebo: the beak tip to
the hole (radial and gap, Touch) and the distance between the reference point and the beak.
Usage: preflight_report.py <truth log> <eval results folder> [<eval results folder> ...]
"""

import json
import sys
from pathlib import Path

import numpy as np

from reseq_arm_autonomy import geometry, layout, model_inputs

TASKS = Path.home() / '.local/state/reseq/arm/tasks'


def read_jsonl(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]


def nearest(samples, wall_s):
    return min(samples, key=lambda sample: abs(sample['t'] - wall_s))


def report_trial(result, samples):
    target = layout.find_target(result['target'])
    folder = TASKS / result['task_id']
    print(f'--- {result["task"]} {result["target"]} success={result["success"]} '
          f'end={result["end_reason"]}')
    print('step  state_tip_xyz(arm frame)   action_translation(m)   action_rotation(rad)'
          ' done  beak_radial  beak_gap  ref_to_beak')
    for event in read_jsonl(folder / 'events.jsonl'):
        if event['event'] != 'answer':
            continue
        data = event['data']
        tip = np.array(data['tip_pose']).reshape(4, 4)
        state = model_inputs.state_vector(data['q'], tip)
        truth = nearest(samples, event['wall_s'])
        beak = np.array(truth['beak'])
        metrics = geometry.touch_metrics(beak, target)
        gap = np.linalg.norm(beak - np.array(truth['reference']))
        print(f'{data["step"]:3d}  {fmt(state[6:9])}  {fmt(data["translation_m"])}  '
              f'{fmt(data["rotation_rad"])}  {int(data["done"])}   '
              f'{metrics["radial_m"] * 1000:7.1f} mm {metrics["gap_m"] * 1000:7.1f} mm '
              f'{gap:.3f} m')
    print(f'scorer end values: {result["last"]}')


def fmt(values):
    return '[' + ' '.join(f'{float(v):+.3f}' for v in values) + ']'


def main():
    samples = read_jsonl(sys.argv[1])
    for folder in sys.argv[2:]:
        for result in json.loads((Path(folder) / 'results.json').read_text())['results']:
            report_trial(result, samples)


if __name__ == '__main__':
    main()
