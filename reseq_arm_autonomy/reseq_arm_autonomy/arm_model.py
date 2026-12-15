"""The arm as the rest of the package sees it, built from the robot URDF text."""

import numpy as np

from . import kinematics, layout


class ArmModel:
    """Kinematics of the arm with three reference frames.

    tip: the end effector for the move commands, for both tasks: the reference point
         layout.TOOL_REFERENCE_IN_WRIST with the camera's axes (x along the tool, y left,
         z up).
    camera: the wrist camera frame cameras_holder_link.
    beak: the physical front of the beak (layout.BEAK_TIP_IN_WRIST), same axes. Touch is
         scored and its goal is set with the beak; use beak_pose_from_tip and
         tip_pose_from_beak to convert.
    """

    def __init__(self, urdf_text):
        joints = kinematics.chain_from_urdf(urdf_text, kinematics.CAMERA_LINK)
        camera_joint = joints[-1]
        self.camera_from_wrist = np.linalg.inv(camera_joint.origin)
        self.wrist_from_camera = camera_joint.origin
        self.tool_from_camera = kinematics.tool_offset_in_camera(
            camera_joint, layout.TOOL_REFERENCE_IN_WRIST)
        beak_from_camera = kinematics.tool_offset_in_camera(camera_joint, layout.BEAK_TIP_IN_WRIST)
        # Where the beak tip is, seen from the reference point (a pure shift, same axes).
        self.beak_in_tip = np.linalg.inv(self.tool_from_camera) @ beak_from_camera
        self.camera = kinematics.ArmKinematics(joints)
        self.tip = kinematics.ArmKinematics(joints, tool_offset=self.tool_from_camera)
        self.joint_names = self.tip.names

    def camera_pose_from_tip(self, tip_pose):
        return tip_pose @ np.linalg.inv(self.tool_from_camera)

    def tip_pose_from_camera(self, camera_pose):
        return camera_pose @ self.tool_from_camera

    def beak_pose_from_tip(self, tip_pose):
        """Pose of the beak tip when the reference point has tip_pose."""
        return tip_pose @ self.beak_in_tip

    def tip_pose_from_beak(self, beak_pose):
        """Pose of the reference point when the beak tip has beak_pose."""
        return beak_pose @ np.linalg.inv(self.beak_in_tip)
