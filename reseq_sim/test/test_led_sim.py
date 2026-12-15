import math

from reseq_sim import led_sim


def test_brightness_is_rounded_and_clamped_like_can_0x75():
    assert led_sim.to_brightness(125.4) == 125
    assert led_sim.to_brightness(125.6) == 126
    assert led_sim.to_brightness(300.0) == 255
    assert led_sim.to_brightness(-3.0) == 0


def test_nan_brightness_is_no_command():
    assert led_sim.to_brightness(math.nan) is None


def test_pose_converts_urdf_rpy_to_quaternion():
    pose = led_sim.to_pose([0.0, 0.02, 0.15, 0.0, 0.0, math.pi / 2])
    assert (pose.position.y, pose.position.z) == (0.02, 0.15)
    assert math.isclose(pose.orientation.z, math.sqrt(0.5))
    assert math.isclose(pose.orientation.w, math.sqrt(0.5))


def test_light_msg_scales_brightness_and_keeps_the_spot_settings():
    params = dict(led_sim.PARAMS, max_intensity=2.0, pose=[0.0, 0.02, 0.15, 0.0, 0.0, 0.0])
    msg = led_sim.light_msg(params, 255)
    assert msg.name == 'led_hp'
    assert msg.type == led_sim.Light.SPOT
    assert msg.intensity == 2.0
    assert msg.pose.position.z == 0.15
    assert msg.direction.x == 1.0
    assert math.isclose(msg.spot_outer_angle, 1.0)
    assert led_sim.light_msg(params, 0).intensity == 0.0
