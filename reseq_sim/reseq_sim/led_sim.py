#!/usr/bin/env python3
"""
Simulated LED HP: applies /led_controller/commands to a Gazebo light.

On the robot the same topic feeds led_controller (CAN 0x75). In simulation the Light message
reaches the world's light_config topic through ros_gz_bridge (see launch/gazebo_launch.py).
"""

import math

from geometry_msgs.msg import Pose
from rclpy import init, spin, try_shutdown
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ros_gz_interfaces.msg import Light
from std_msgs.msg import ColorRGBA, Float64MultiArray

PARAMS = {
    'light_name': 'led_hp',
    'pose': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    'max_intensity': 1.0,
    'diffuse': [1.0, 1.0, 1.0, 1.0],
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


def to_brightness(value):
    """Round and clamp a command to the uint8 sent on CAN 0x75, None if NaN."""
    if value is None or math.isnan(value):
        return None
    return int(min(max(round(value), 0), 255))


def to_pose(xyzrpy):
    """Pose from x y z roll pitch yaw, as in the URDF."""
    x, y, z, roll, pitch, yaw = xyzrpy
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
    pose.orientation.w = cr * cp * cy + sr * sp * sy
    pose.orientation.x = sr * cp * cy - cr * sp * sy
    pose.orientation.y = cr * sp * cy + sr * cp * sy
    pose.orientation.z = cr * cp * sy - sr * sp * cy
    return pose


def light_msg(params, brightness):
    """Full Light message: Gazebo applies every field, the pose included."""
    msg = Light()
    msg.name = params['light_name']
    msg.type = Light.SPOT
    msg.pose = to_pose(params['pose'])
    msg.diffuse = ColorRGBA(**dict(zip('rgba', map(float, params['diffuse']))))
    msg.specular = ColorRGBA(**dict(zip('rgba', map(float, params['specular']))))
    msg.direction.x, msg.direction.y, msg.direction.z = map(float, params['direction'])
    msg.intensity = float(params['max_intensity'] * brightness / 255.0)
    for key in (
        'range',
        'attenuation_constant',
        'attenuation_linear',
        'attenuation_quadratic',
        'spot_inner_angle',
        'spot_outer_angle',
        'spot_falloff',
    ):
        setattr(msg, key, float(params[key]))
    return msg


class LedSim(Node):
    def __init__(self):
        super().__init__('led_sim')
        self.params = {
            key: self.declare_parameter(key, default).value for key, default in PARAMS.items()
        }
        self.brightness = 0  # the light starts off, as the firmware does
        self.pub = self.create_publisher(Light, '/led_hp/light_config', 10)
        self.create_subscription(
            Float64MultiArray, '/led_controller/commands', self.command_callback, 10
        )
        self.get_logger().info(f'LED sim ready, light "{self.params["light_name"]}"')

    def command_callback(self, msg):
        if len(msg.data) != 1:
            self.get_logger().warn(f'Expected 1 value (brightness), got {len(msg.data)}')
            return
        brightness = to_brightness(msg.data[0])
        if brightness is None or brightness == self.brightness:
            return
        self.pub.publish(light_msg(self.params, brightness))
        self.brightness = brightness
        self.get_logger().info(f'LED brightness {brightness}')


def main(args=None):
    init(args=args)
    try:
        node = LedSim()
        spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try_shutdown()


if __name__ == '__main__':
    main()
