"""Log the true poses from Gazebo at 5 Hz, for the preflight check. Stop it with SIGTERM.

Usage: truth_log.py <out.jsonl>
Each line: wall time, sim time, the arm base pose, the command reference point and the beak
tip in the world frame (from the wrist link pose and the constants in layout.py).
"""

import json
import signal
import sys
import time

import numpy as np

from reseq_arm_autonomy import layout
from reseq_arm_autonomy.ground_truth import GroundTruth

PERIOD_S = 0.2


def point_in_world(wrist, point):
    return (wrist @ np.array([*point, 1.0]))[:3].round(5).tolist()


def main():
    running = [True]
    signal.signal(signal.SIGTERM, lambda *_: running.__setitem__(0, False))
    truth = GroundTruth('dexterity')
    truth.wait_ready()
    with open(sys.argv[1], 'a') as out:
        while running[0]:
            _, wrist, sim_time = truth.snapshot()
            line = {
                't': round(time.time(), 3), 'sim': round(sim_time, 3),
                'base': truth.arm_base_pose().round(5).flatten().tolist(),
                'reference': point_in_world(wrist, layout.TOOL_REFERENCE_IN_WRIST),
                'beak': point_in_world(wrist, layout.BEAK_TIP_IN_WRIST),
            }
            out.write(json.dumps(line) + '\n')
            out.flush()
            time.sleep(PERIOD_S)
    truth.close()


if __name__ == '__main__':
    main()
