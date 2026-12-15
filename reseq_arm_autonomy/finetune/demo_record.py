"""Save the demo camera images with their times. ROS node; stop it with Ctrl-C (SIGINT).

The bridge for /demo_cam must be running:
  ros2 run ros_gz_bridge parameter_bridge /demo_cam@sensor_msgs/msg/Image[gz.msgs.Image
Frames go to <folder>/<epoch milliseconds>.jpg, so the video can follow the real time.
"""

import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

from reseq_arm_autonomy import layout
from reseq_arm_autonomy.ground_truth import GroundTruth


class Recorder(Node):
    def __init__(self, folder):
        super().__init__('demo_recorder')
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.bridge = CvBridge()
        self.truth = GroundTruth('dexterity')
        self.poses_path = self.folder / 'poses.jsonl'
        self.create_subscription(Image, '/demo_cam', self.save, 5)

    def save(self, message):
        picture = self.bridge.imgmsg_to_cv2(message, 'bgr8')
        stamp = int(time.time() * 1000)
        cv2.imwrite(str(self.folder / f'{stamp}.jpg'), picture, [cv2.IMWRITE_JPEG_QUALITY, 85])
        self.log_points(stamp)

    def log_points(self, stamp):
        """The command reference point and the real beak tip in the world (Gazebo true poses)."""
        try:
            _, wrist, _ = self.truth.snapshot()
        except AttributeError:
            return
        tip = wrist @ np.array([*layout.TOOL_REFERENCE_IN_WRIST, 1.0])
        beak = wrist @ np.array([*layout.BEAK_TIP_IN_WRIST, 1.0])
        record = {'t': stamp, 'tip': tip[:3].round(4).tolist(), 'beak': beak[:3].round(4).tolist()}
        with self.poses_path.open('a') as file:
            file.write(json.dumps(record) + '\n')


def main():
    rclpy.init()
    node = Recorder(sys.argv[1])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.truth.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
