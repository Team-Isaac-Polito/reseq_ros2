"""Compare the arm model's forward kinematics with Gazebo's true wrist pose, at a few poses.

Run with the sim up (VM). Prints, per pose, the camera position error between the model
(arm base from the model pose plus the fixed offset) and Gazebo, in world x, y, z (mm).
"""

import threading

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor

from reseq_arm_autonomy.evaluate import DescriptionNode, call, stow_arm, wait_for_arm, wait_idle
from reseq_arm_autonomy.ground_truth import GroundTruth

POSES = [
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [1.3, 0.0, 2.2, 0.0, 0.95, 0.0],
    [1.0, 0.2, 1.8, 0.5, 0.6, 1.57],
    [0.6, 0.0, 1.2, 0.0, 0.3, 0.0],
    [0.9, -0.2, 1.5, -0.4, 0.8, -1.57],
]


def main():
    rclpy.init()
    node = DescriptionNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    truth = GroundTruth('dexterity')
    arm = wait_for_arm(node)
    truth.wait_ready()
    stow_arm()
    for q in POSES:
        call('goto_joints', {'q': q})
        wait_idle()
        eef = call('get_eef')
        camera_truth, _, _ = truth.camera_and_tip(arm)
        camera_fk = truth.arm_base_pose() @ np.array(eef['camera'])
        error = (camera_truth[:3, 3] - camera_fk[:3, 3]) * 1000
        print('q', q, 'camera truth - fk (mm)', error.round(1).tolist(), flush=True)
    truth.close()


if __name__ == '__main__':
    main()
