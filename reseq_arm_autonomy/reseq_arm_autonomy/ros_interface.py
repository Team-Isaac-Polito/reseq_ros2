"""ROS side of the arm manager: sensors, command output, arm model and status."""

import json
import queue
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from geometry_msgs.msg import Vector3
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64MultiArray, String

from .api_server import make_server
from .arm_model import ArmModel
from .core import Tasks
from .parameters import DEFAULTS

# The beak stays open for Inspect and Touch.
BEAK_OPEN = 1.0
JOYSTICK_DEADBAND = 0.02


class RosInterface(Node):
    def __init__(self):
        super().__init__('arm_manager')
        self.cfg = {}
        for name, default in DEFAULTS.items():
            self.cfg[name] = self.declare_parameter(name, default).value

        self.tasks = Tasks(clock=self.sim_seconds)
        self.requests = queue.Queue(maxsize=32)
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='arm-model')

        self.arm = None
        self.joint_positions = {}
        self.image = None
        self.received = {}  # name -> time.monotonic() of the last message
        self.joystick_time = None
        self.traction_status = None
        self.gate_text = 'idle'

        self._create_topics()
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        period = 1.0 / float(self.cfg['servo_rate_hz'])
        self.create_timer(period, self._tick, clock=self.steady)

        self.server = make_server(self, int(self.cfg['api_port']))
        self.http_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.http_thread.start()
        self.get_logger().info(f'Arm API: http://127.0.0.1:{self.cfg["api_port"]}')

    def sim_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _create_topics(self):
        cfg = self.cfg
        sensor_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.command_pub = self.create_publisher(Float64MultiArray, cfg['arm_command_topic'], 10)
        self.beak_pub = self.create_publisher(Float64MultiArray, cfg['beak_command_topic'], 10)
        self.status_pub = self.create_publisher(String, cfg['status_topic'], 10)
        self.create_subscription(String, '/robot_description', self._description_cb, latched)
        self.create_subscription(JointState, cfg['joint_topic'], self._joint_cb, 10)
        self.create_subscription(Image, cfg['camera_topic'], self._image_cb, sensor_qos)
        self.create_subscription(Vector3, cfg['joystick_topic'], self._joystick_cb, 10)
        self.create_subscription(String, cfg['traction_status_topic'], self._traction_cb, 5)

    # ---- Topic callbacks ----

    def _description_cb(self, message):
        if self.arm is not None:
            return
        try:
            self.arm = ArmModel(message.data)
        except (ValueError, KeyError) as exc:
            self.get_logger().error(f'Could not build the arm model: {exc}')

    def _joint_cb(self, message):
        for name, position in zip(message.name, message.position):
            self.joint_positions[name] = float(position)
        self.received['joints'] = time.monotonic()

    def _image_cb(self, message):
        self.image = message
        self.received['camera'] = time.monotonic()

    def _joystick_cb(self, message):
        norm = float(np.linalg.norm([message.x, message.y, message.z]))
        if norm > JOYSTICK_DEADBAND:
            self.joystick_time = time.monotonic()

    def _traction_cb(self, message):
        try:
            self.traction_status = json.loads(message.data)
        except ValueError:
            self.traction_status = None
        self.received['traction'] = time.monotonic()

    # ---- Reading the robot ----

    def age(self, name):
        value = self.received.get(name)
        if value is None:
            return None
        return time.monotonic() - value

    def joint_vector(self):
        """Arm joint angles in the arm model's order, or None if any is missing."""
        if self.arm is None:
            return None
        values = []
        for name in self.arm.joint_names:
            if name not in self.joint_positions:
                return None
            values.append(self.joint_positions[name])
        return np.array(values)

    def image_rgb(self):
        """The latest camera image as an HxWx3 uint8 array, and its sim time in seconds."""
        message = self.image
        if message is None or message.encoding != 'rgb8':
            return None, None
        data = np.frombuffer(message.data, dtype=np.uint8)
        image = data.reshape(message.height, message.width, 3).copy()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        return image, stamp

    def other_command_publishers(self):
        """Publishers on the arm command topic besides this node."""
        total = self.count_publishers(self.cfg['arm_command_topic'])
        return max(0, total - 1)

    def joystick_active(self):
        if self.joystick_time is None:
            return False
        return (time.monotonic() - self.joystick_time) < 1.0

    # ---- Output ----

    def publish_velocity(self, velocity):
        self.command_pub.publish(Float64MultiArray(data=[float(v) for v in velocity]))

    def publish_beak_open(self):
        self.beak_pub.publish(Float64MultiArray(data=[BEAK_OPEN]))

    def publish_status(self, state):
        self.status_pub.publish(String(data=json.dumps(state, allow_nan=False)))
