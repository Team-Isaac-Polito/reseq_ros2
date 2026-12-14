import math

from reseq_ros2.led_sim import PARAMS, light_msg, to_brightness, to_pose
from ros_gz_interfaces.msg import Light


def test_brightness_is_rounded_and_clamped_like_can_0x75():
    assert to_brightness(125.4) == 125
    assert to_brightness(125.6) == 126
    assert to_brightness(300.0) == 255
    assert to_brightness(-3.0) == 0


def test_nan_brightness_is_no_command():
    assert to_brightness(math.nan) is None


def test_pose_converts_urdf_rpy_to_quaternion():
    pose = to_pose([0.0, 0.02, 0.15, 0.0, 0.0, math.pi / 2])
    assert (pose.position.y, pose.position.z) == (0.02, 0.15)
    assert math.isclose(pose.orientation.z, math.sqrt(0.5))
    assert math.isclose(pose.orientation.w, math.sqrt(0.5))


def test_light_msg_scales_brightness_and_keeps_the_spot_settings():
    params = dict(PARAMS, max_intensity=2.0, pose=[0.0, 0.02, 0.15, 0.0, 0.0, 0.0])
    msg = light_msg(params, 255)
    assert msg.name == 'led_hp'
    assert msg.type == Light.SPOT
    assert msg.intensity == 2.0
    assert msg.pose.position.z == 0.15
    assert msg.direction.x == 1.0
    assert math.isclose(msg.spot_outer_angle, 1.0)
    assert light_msg(params, 0).intensity == 0.0
