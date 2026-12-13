"""Simulated MOD1 LED HP: applies /led_controller/commands to a Gazebo light.

On the robot the same topic feeds led_controller (CAN 0x75). Gazebo Fortress (ign) and
Harmonic (gz) both expose the /world/<world>/light_config service, called through their CLI.
"""

import math
import re
import shutil
import subprocess
import threading

import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

CLIS = {'gz': 'gz.msgs', 'ign': 'ignition.msgs'}
WORLD_SERVICE = re.compile(r'^/world/([^/\s]+)/light_config$', re.MULTILINE)


def to_brightness(value):
    """Rounds and clamps a command to the uint8 sent on CAN 0x75, None if NaN."""
    if value is None or math.isnan(value):
        return None
    return int(min(max(round(value), 0), 255))


def find_cli(preferred=''):
    """Returns (executable, message package) of the available Gazebo CLI."""
    for cli in [preferred] if preferred else list(CLIS):
        if cli in CLIS and shutil.which(cli):
            return cli, CLIS[cli]
    return None, None


def find_world(service_list):
    """Returns the world exposing light_config in a `service -l` output."""
    match = WORLD_SERVICE.search(service_list)
    return match.group(1) if match else None


def _vec(name, values, keys):
    return f'{name} {{' + ' '.join(f'{k}: {v:g}' for k, v in zip(keys, values)) + '}'


def light_request(params, intensity):
    """Text-format Light message: everything except the pose, which Gazebo keeps."""
    fields = [
        f'name: "{params["light_name"]}"',
        'type: SPOT',
        f'intensity: {intensity:g}',
        _vec('diffuse', params['diffuse'], 'rgba'),
        _vec('specular', params['specular'], 'rgba'),
        _vec('direction', params['direction'], 'xyz'),
    ]
    fields += [
        f'{key}: {params[key]:g}'
        for key in (
            'range',
            'attenuation_constant',
            'attenuation_linear',
            'attenuation_quadratic',
            'spot_inner_angle',
            'spot_outer_angle',
            'spot_falloff',
        )
    ]
    return ' '.join(fields + ['cast_shadows: false'])


class LedSim(Node):
    def __init__(self):
        super().__init__('led_sim')
        self.params = {
            'light_name': self.declare_parameter('light_name', 'led_hp').value,
            'max_intensity': self.declare_parameter('max_intensity', 1.0).value,
            'diffuse': list(self.declare_parameter('diffuse', [1.0, 1.0, 1.0, 1.0]).value),
            'specular': list(self.declare_parameter('specular', [0.2, 0.2, 0.2, 1.0]).value),
            'direction': list(self.declare_parameter('direction', [1.0, 0.0, 0.0]).value),
            'range': self.declare_parameter('range', 6.0).value,
            'attenuation_constant': self.declare_parameter('attenuation_constant', 0.2).value,
            'attenuation_linear': self.declare_parameter('attenuation_linear', 0.1).value,
            'attenuation_quadratic': self.declare_parameter('attenuation_quadratic', 0.02).value,
            'spot_inner_angle': self.declare_parameter('spot_inner_angle', 0.6).value,
            'spot_outer_angle': self.declare_parameter('spot_outer_angle', 1.0).value,
            'spot_falloff': self.declare_parameter('spot_falloff', 1.0).value,
        }
        self.cli, self.msgs = find_cli(self.declare_parameter('gz_cli', '').value)
        if self.cli is None:
            raise RuntimeError('No Gazebo CLI (gz or ign) found in PATH')
        self.world = self.declare_parameter('world', '').value or None

        self.wanted = None  # latest brightness, applied by the worker thread
        self.applied = 0  # the light starts off, as the firmware does
        self.cv = threading.Condition()
        self.create_subscription(
            Float64MultiArray, '/led_controller/commands', self.command_callback, 10
        )
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info(f'LED sim ready ({self.cli}), light "{self.params["light_name"]}"')

    def command_callback(self, msg):
        if len(msg.data) != 1:
            self.get_logger().warn(f'Expected 1 value (brightness), got {len(msg.data)}')
            return
        brightness = to_brightness(msg.data[0])
        if brightness is None:
            return
        with self.cv:
            self.wanted = brightness
            self.cv.notify()

    def worker(self):
        while rclpy.ok():
            with self.cv:
                self.cv.wait_for(lambda: self.wanted is not None and self.wanted != self.applied)
                brightness = self.wanted
            if self.apply(brightness):
                self.applied = brightness
                self.get_logger().info(f'LED brightness {brightness}')
            else:
                # Retry on the next command or after a pause, like the hardware interface
                threading.Event().wait(1.0)

    def run(self, args, timeout=5.0):
        try:
            res = subprocess.run(
                [self.cli, *args], capture_output=True, text=True, timeout=timeout, check=False
            )
        except subprocess.TimeoutExpired:
            return None
        return res.stdout if res.returncode == 0 else None

    def apply(self, brightness):
        if self.world is None:
            self.world = find_world(self.run(['service', '-l']) or '')
            if self.world is None:
                self.get_logger().warn(
                    'Gazebo light_config service not found yet', throttle_duration_sec=5.0
                )
                return False
        intensity = self.params['max_intensity'] * brightness / 255.0
        out = self.run(
            [
                'service',
                '-s',
                f'/world/{self.world}/light_config',
                '--reqtype',
                f'{self.msgs}.Light',
                '--reptype',
                f'{self.msgs}.Boolean',
                '--timeout',
                '3000',
                '--req',
                light_request(self.params, intensity),
            ]
        )
        if out is None or 'true' not in out:
            self.get_logger().warn(f'light_config failed for brightness {brightness}')
            return False
        return True


def main(args=None):
    rclpy.init(args=args)
    try:
        node = LedSim()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
