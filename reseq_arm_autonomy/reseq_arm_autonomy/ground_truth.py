"""True poses from Gazebo: the robot model and the arm links (not from TF or joint states)."""

import threading
import time

import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode

from . import geometry, layout

MODEL = 'reseq'
WRIST_LINK = 'arm_roll_wrist_link'


def pose_of(message):
    p = message.position
    q = message.orientation
    return geometry.pose_from_quaternion([p.x, p.y, p.z], q.x, q.y, q.z, q.w)

SET_POSE_TRIES = 4


class GroundTruth:
    """Subscribes to Gazebo's dynamic pose topic of the world."""

    def __init__(self, world):
        self.world = world
        self.node = GazeboNode()
        self.lock = threading.Lock()
        self.model_pose = None
        self.wrist_in_model = None
        self.sim_time = 0.0
        self.topic = f'/world/{world}/dynamic_pose/info'
        self.node.subscribe(Pose_V, self.topic, self._callback)

    def close(self):
        # Release gz transport while Python is still running (see traction's evaluate.py).
        self.node.unsubscribe(self.topic)
        self.node = None

    def _callback(self, message):
        model = None
        wrist = None
        for pose in message.pose:
            if pose.name == MODEL:
                model = pose_of(pose)
            elif pose.name == WRIST_LINK:
                wrist = pose_of(pose)
        stamp = message.header.stamp
        with self.lock:
            if model is not None:
                self.model_pose = model
            if wrist is not None:
                self.wrist_in_model = wrist
            self.sim_time = stamp.sec + stamp.nsec / 1e9

    def wait_ready(self, timeout_s=30.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self.lock:
                ready = self.model_pose is not None and self.wrist_in_model is not None
            if ready:
                return
            time.sleep(0.2)
        raise RuntimeError('No Gazebo pose for the robot or its wrist link')

    def snapshot(self):
        """(model pose, wrist pose, sim time), all in the world frame, from one callback."""
        with self.lock:
            model = self.model_pose.copy()
            wrist = model @ self.wrist_in_model
            return model, wrist, self.sim_time

    def camera_and_tip(self, arm_model):
        """True world poses of the wrist camera and of the virtual tool tip."""
        _, wrist, sim_time = self.snapshot()
        camera = wrist @ arm_model.wrist_from_camera
        tip = camera @ arm_model.tool_from_camera
        return camera, tip, sim_time

    def arm_base_pose(self):
        model, _, _ = self.snapshot()
        offset = np.eye(4)
        offset[:3, 3] = layout.ARM_BASE_IN_BASE_LINK
        return model @ offset

    def set_robot_pose(self, x, y, yaw, z=0.12, timeout_ms=3000):
        """Teleport the robot model. The wheels settle on the floor afterwards."""
        request = Pose()
        request.name = MODEL
        request.position.x = x
        request.position.y = y
        request.position.z = z
        qx, qy, qz, qw = geometry.quaternion_from_pose(geometry.yaw_pose(0, 0, 0, yaw))
        request.orientation.x = qx
        request.orientation.y = qy
        request.orientation.z = qz
        request.orientation.w = qw
        # The service sometimes times out while the sim is busy; asking again works.
        for _ in range(SET_POSE_TRIES):
            ok, reply = self.node.request(
                f'/world/{self.world}/set_pose', request, Pose, Boolean, timeout_ms)
            if ok and reply.data:
                return
            time.sleep(1.0)
        raise RuntimeError('Gazebo refused the set_pose request')
