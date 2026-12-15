"""The arm as the rest of the package sees it, built from the robot URDF text."""

import numpy as np

from . import kinematics, layout


class ArmModel:
    """Kinematics of the arm with two reference points.

    tip: the end effector. A virtual tool tip (see layout.TOOL_TIP_IN_WRIST) with the
         camera's axes (x along the tool, y left, z up).
    camera: the wrist camera frame cameras_holder_link.
    """

    def __init__(self, urdf_text):
        joints = kinematics.chain_from_urdf(urdf_text, kinematics.CAMERA_LINK)
        camera_joint = joints[-1]
        self.camera_from_wrist = np.linalg.inv(camera_joint.origin)
        self.wrist_from_camera = camera_joint.origin
        self.tool_from_camera = kinematics.tool_offset_in_camera(
            camera_joint, layout.TOOL_TIP_IN_WRIST)
        self.camera = kinematics.ArmKinematics(joints)
        self.tip = kinematics.ArmKinematics(joints, tool_offset=self.tool_from_camera)
        self.joint_names = self.tip.names

    def camera_pose_from_tip(self, tip_pose):
        return tip_pose @ np.linalg.inv(self.tool_from_camera)

    def tip_pose_from_camera(self, camera_pose):
        return camera_pose @ self.tool_from_camera
