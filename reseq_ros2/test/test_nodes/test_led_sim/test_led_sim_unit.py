import math

from reseq_ros2.led_sim import find_world, light_request, to_brightness

PARAMS = {
    'light_name': 'led_hp',
    'diffuse': [1.0, 0.95, 0.85, 1.0],
    'specular': [0.2, 0.2, 0.2, 1.0],
    'direction': [1.0, 0.0, 0.0],
    'range': 6.0,
    'attenuation_constant': 0.2,
    'attenuation_linear': 0.1,
    'attenuation_quadratic': 0.02,
    'spot_inner_angle': 0.6,
    'spot_outer_angle': 1.0,
    'spot_falloff': 1.0,
}


def test_brightness_is_rounded_and_clamped_like_can_0x75():
    assert to_brightness(125.4) == 125
    assert to_brightness(125.6) == 126
    assert to_brightness(300.0) == 255
    assert to_brightness(-3.0) == 0


def test_nan_brightness_is_no_command():
    assert to_brightness(math.nan) is None


def test_world_is_found_from_service_list():
    services = '/world/simple_course/create\n/world/simple_course/light_config\n/gazebo/x\n'
    assert find_world(services) == 'simple_course'
    assert find_world('/world/simple_course/create\n') is None


def test_light_request_sets_intensity_and_keeps_pose():
    req = light_request(PARAMS, 0.5)
    assert 'name: "led_hp"' in req
    assert 'intensity: 0.5' in req
    assert 'diffuse {r: 1 g: 0.95 b: 0.85 a: 1}' in req
    assert 'direction {x: 1 y: 0 z: 0}' in req
    assert 'spot_outer_angle: 1' in req
    assert 'pose' not in req
