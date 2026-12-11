"""Integration test of the scaler node over the ROS graph.

The real scaler executable is started with the mk2 parameters. The test node plays the
remote controller (streaming /remote), fakes the services the scaler calls, and checks
what the scaler publishes and requests.
"""

import unittest

import launch_testing
import launch_testing.asserts
import pytest
import rclpy
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch_ros.actions import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

from reseq_interfaces.msg import Remote

from helpers import (
    BBLUE,
    BRED,
    S1,
    buttons,
    load_description_config,
    remote,
    spin_for,
    spin_until,
)

CONSTS = load_description_config('mk2', 'scaler_consts.yaml')['scaler_consts']
TIMEOUT = 10.0
STATE_PERIOD = 0.2

SETBOOL_SERVICES = (
    '/ftl_controller/enable',
    '/pivot_controller/enable',
    '/pivot_controller/pivot_on_head',
    '/cartesian_arm_controller/switch_vel',
)
TRIGGER_SERVICES = ('/cartesian_arm_controller/go_home',)


@pytest.mark.launch_test
def generate_test_description():
    scaler = Node(
        package='reseq_ros2',
        executable='scaler',
        name='scaler',
        parameters=[
            {
                'r_linear_vel': CONSTS['r_linear_vel'],
                'r_inverse_radius': CONSTS['r_inverse_radius'],
                'r_angular_vel': CONSTS['r_angular_vel'],
                'arm_input_scale': CONSTS['arm_input_scale'],
                'arm_input_deadzone': CONSTS['arm_input_deadzone'],
                'arm_vel_topic': CONSTS['arm_vel_topic'],
                'autonomy_state_period': STATE_PERIOD,
            }
        ],
    )
    return LaunchDescription([scaler, launch_testing.actions.ReadyToTest()]), {'scaler': scaler}


class TestScalerNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('scaler_tester')
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)

        cls.remote_pub = cls.node.create_publisher(
            Remote, '/remote', QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        cls.cmd_vel = []
        cls.autonomy = []
        cls.node.create_subscription(Twist, '/cmd_vel_teleop', cls.cmd_vel.append, 10)
        cls.node.create_subscription(Bool, '/autonomy/enabled', cls.autonomy.append, 10)

        cls.requests = {name: [] for name in SETBOOL_SERVICES + TRIGGER_SERVICES}
        for name in SETBOOL_SERVICES:
            cls.node.create_service(SetBool, name, cls._recorder(name, SetBool))
        for name in TRIGGER_SERVICES:
            cls.node.create_service(Trigger, name, cls._recorder(name, Trigger))

        assert spin_until(
            cls.executor,
            lambda: (
                cls.node.count_subscribers('/remote') > 0
                and cls.node.count_publishers('/cmd_vel_teleop') > 0
            ),
            TIMEOUT,
        ), 'scaler did not come up'

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _recorder(cls, name, srv_type):
        def callback(request, response):
            cls.requests[name].append(request)
            response.success = True
            return response

        return callback

    def stream(self, **kwargs):
        msg = remote(**kwargs)
        return lambda: self.remote_pub.publish(msg)

    def settle(self, **kwargs):
        """Stream a steady remote state until the scaler has reacted to it."""
        spin_for(self.executor, 0.5, every=self.stream(**kwargs))
        for reqs in self.requests.values():
            reqs.clear()
        self.cmd_vel.clear()
        self.autonomy.clear()

    def test_forward_stick_drives_forward(self):
        self.settle()
        got = spin_until(
            self.executor,
            lambda: any(abs(m.linear.x - CONSTS['r_linear_vel'][1]) < 1e-6 for m in self.cmd_vel),
            TIMEOUT,
            every=self.stream(ry=1.0),
        )
        self.assertTrue(got, f'no full-forward command, last: {self.cmd_vel[-1:]}')

    def test_centered_stick_stops(self):
        self.settle(ry=1.0)
        got = spin_until(
            self.executor,
            lambda: bool(self.cmd_vel) and self.cmd_vel[-1].linear.x == 0.0,
            TIMEOUT,
            every=self.stream(),
        )
        self.assertTrue(got)
        self.assertEqual(self.cmd_vel[-1].angular.z, 0.0)

    def test_s1_switch_enables_and_disables_autonomy(self):
        self.settle()
        on = spin_until(
            self.executor,
            lambda: any(m.data for m in self.autonomy),
            TIMEOUT,
            every=self.stream(btns=buttons(down=(S1,))),
        )
        self.assertTrue(on, 'S1 down did not enable autonomy')
        self.autonomy.clear()
        off = spin_until(
            self.executor,
            lambda: bool(self.autonomy) and not self.autonomy[-1].data,
            TIMEOUT,
            every=self.stream(),
        )
        self.assertTrue(off, 'S1 up did not disable autonomy')

    def test_autonomy_state_is_latched_for_late_subscribers(self):
        self.settle(btns=buttons(down=(S1,)))
        received = []
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sub = self.node.create_subscription(Bool, '/autonomy/enabled', received.append, latched)
        try:
            # No /remote is streamed: the state must come from the latched sample
            self.assertTrue(spin_until(self.executor, lambda: bool(received), TIMEOUT))
            self.assertTrue(received[0].data)
        finally:
            self.node.destroy_subscription(sub)
        self.settle()

    def test_autonomy_state_is_republished_periodically(self):
        self.settle(btns=buttons(down=(S1,)))
        got = spin_until(self.executor, lambda: len(self.autonomy) >= 3, TIMEOUT)
        self.assertTrue(got, 'autonomy state was not re-published')
        self.assertTrue(all(m.data for m in self.autonomy))
        self.settle()

    def test_red_button_triggers_no_action(self):
        self.settle()
        for _ in range(3):
            spin_for(self.executor, 0.3, every=self.stream(btns=buttons(pressed=(BRED,))))
            spin_for(self.executor, 0.3, every=self.stream())
        self.assertEqual({k: v for k, v in self.requests.items() if v}, {})
        self.assertTrue(all(not m.data for m in self.autonomy), 'autonomy changed')

    def test_blue_button_switches_to_pivot_mode(self):
        self.settle()
        got = spin_until(
            self.executor,
            lambda: (
                bool(self.requests['/pivot_controller/enable'])
                and bool(self.requests['/ftl_controller/enable'])
            ),
            TIMEOUT,
            every=self.stream(btns=buttons(pressed=(BBLUE,))),
        )
        self.assertTrue(got)
        self.assertTrue(self.requests['/pivot_controller/enable'][-1].data)
        self.assertFalse(self.requests['/ftl_controller/enable'][-1].data)
        self.settle()

    def test_autonomy_service(self):
        client = self.node.create_client(SetBool, '/autonomy/enable')
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=TIMEOUT))
            self.autonomy.clear()
            future = client.call_async(SetBool.Request(data=True))
            self.assertTrue(spin_until(self.executor, future.done, TIMEOUT))
            self.assertTrue(future.result().success)
            self.assertTrue(spin_until(self.executor, lambda: bool(self.autonomy), TIMEOUT))
            self.assertTrue(self.autonomy[-1].data)
        finally:
            self.node.destroy_client(client)
            # Moving S1 brings the state back under switch control
            self.settle(btns=buttons(down=(S1,)))
            self.settle()


@launch_testing.post_shutdown_test()
class TestScalerShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info, scaler):
        launch_testing.asserts.assertExitCodes(proc_info, process=scaler)
