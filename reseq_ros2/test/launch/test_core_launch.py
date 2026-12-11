"""Launch test of the core control stack (reseq_core_launch.py) with the mk2 vcan config.

The configuration is generated exactly as reseq_launch.py does, then the core launch file
is started. The test checks the started nodes, their parameters against the YAML files,
and the whole teleop chain: /remote -> scaler -> cmd_vel_mux -> ftl_controller ->
per-module diff drive commands, including the autonomy arbitration driven by S1.
No hardware, CAN interface or simulator is needed.
"""

import os
import unittest

import launch_testing
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, TwistStamped
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rcl_interfaces.srv import GetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from reseq_interfaces.msg import Remote

from helpers import S1, buttons, load_description_config, remote, spin_until

VERSION = 'mk2'
CONFIG_FILE = 'reseq_mk2_vcan.yaml'
TIMEOUT = 20.0

ROBOT = load_description_config(VERSION, CONFIG_FILE)
SCALER = load_description_config(VERSION, 'scaler_consts.yaml')['scaler_consts']
FTL = load_description_config(VERSION, 'ftl_controller_consts.yaml')['ftl_controller_consts']
ADDRESSES = [m['address'] for m in ROBOT['modules']]
EXPECTED_NODES = ('ftl_controller', 'pivot_controller', 'scaler', 'cmd_vel_mux')


@pytest.mark.launch_test
def generate_test_description():
    description_share = get_package_share_directory('reseq_description')
    generate_configs = ExecuteProcess(
        cmd=[
            'python3',
            os.path.join(description_share, 'scripts', 'generate_configs.py'),
            CONFIG_FILE,
            '--version',
            VERSION,
            '--no_arm_controllers',
        ],
        name='generate_configs',
        output='screen',
    )
    core = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('reseq_ros2'), 'launch', 'reseq_core_launch.py'
            )
        ),
        launch_arguments={'version': VERSION, 'config_file': CONFIG_FILE}.items(),
    )
    return LaunchDescription(
        [
            generate_configs,
            RegisterEventHandler(OnProcessExit(target_action=generate_configs, on_exit=[core])),
            launch_testing.actions.ReadyToTest(),
        ]
    ), {'generate_configs': generate_configs}


class TestCoreLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('core_launch_tester')
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)

        cls.remote_pub = cls.node.create_publisher(
            Remote, '/remote', QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        cls.module_cmds = {i: [] for i in range(1, len(ADDRESSES) + 1)}
        for i, msgs in cls.module_cmds.items():
            cls.node.create_subscription(
                TwistStamped, f'/diff_controller{i}/cmd_vel', msgs.append, 10
            )
        cls.cmd_vel = []
        cls.cmd_source = []
        cls.health = []
        cls.node.create_subscription(Twist, '/cmd_vel', cls.cmd_vel.append, 10)
        cls.node.create_subscription(
            String, '/autonomy/cmd_source', lambda m: cls.cmd_source.append(m.data), 10
        )
        cls.node.create_subscription(
            String, '/autonomy/health', lambda m: cls.health.append(m.data), 10
        )

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self.assertTrue(
            spin_until(
                self.executor,
                lambda: set(EXPECTED_NODES) <= set(self.node.get_node_names()),
                TIMEOUT,
            ),
            f'nodes up: {sorted(self.node.get_node_names())}',
        )

    def stream(self, **kwargs):
        msg = remote(**kwargs)
        return lambda: self.remote_pub.publish(msg)

    def get_params(self, node_name, names):
        client = self.node.create_client(GetParameters, f'/{node_name}/get_parameters')
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=TIMEOUT))
            future = client.call_async(GetParameters.Request(names=list(names)))
            self.assertTrue(spin_until(self.executor, future.done, TIMEOUT))
            values = future.result().values
            return {n: parameter_value_to_python(v) for n, v in zip(names, values)}
        finally:
            self.node.destroy_client(client)

    def last_status(self):
        """Last (cmd_source, health) pair published together by cmd_vel_mux."""
        n = min(len(self.cmd_source), len(self.health))
        return (self.cmd_source[n - 1], self.health[n - 1]) if n else None

    def clear(self):
        for msgs in self.module_cmds.values():
            msgs.clear()
        self.cmd_vel.clear()
        self.cmd_source.clear()
        self.health.clear()

    def test_ftl_controller_parameters_match_config(self):
        params = self.get_params('ftl_controller', ['a', 'b', 'modules'])
        self.assertAlmostEqual(params['a'], FTL['a'])
        self.assertAlmostEqual(params['b'], FTL['b'])
        self.assertEqual(list(params['modules']), ADDRESSES)

    def test_scaler_parameters_match_config(self):
        names = ['r_linear_vel', 'r_inverse_radius', 'r_angular_vel', 'arm_input_scale']
        params = self.get_params('scaler', names + ['torque_modules', 'arm_vel_topic'])
        for name in names:
            self.assertEqual(
                pytest.approx(list(params[name]) if name != 'arm_input_scale' else params[name]),
                SCALER[name],
                name,
            )
        self.assertEqual(params['arm_vel_topic'], SCALER['arm_vel_topic'])
        self.assertEqual(list(params['torque_modules']), list(range(2, ROBOT['num_modules'] + 1)))

    def test_one_drive_controller_per_module(self):
        for i in self.module_cmds:
            self.assertGreater(self.node.count_subscribers(f'/diff_controller{i}/cmd_vel'), 0)
            self.assertGreater(self.node.count_publishers(f'/diff_controller{i}/cmd_vel'), 0)
        self.assertEqual(
            self.node.count_publishers(f'/diff_controller{len(ADDRESSES) + 1}/cmd_vel'), 0
        )

    def test_remote_forward_drives_every_module_forward(self):
        top_speed = SCALER['r_linear_vel'][1]
        self.clear()

        def all_modules_forward():
            return all(
                msgs and abs(msgs[-1].twist.linear.x - top_speed) < 1e-6
                for msgs in self.module_cmds.values()
            )

        self.assertTrue(
            spin_until(self.executor, all_modules_forward, TIMEOUT, every=self.stream(ry=1.0)),
            {i: msgs[-1:] for i, msgs in self.module_cmds.items()},
        )
        for msgs in self.module_cmds.values():
            self.assertAlmostEqual(msgs[-1].twist.angular.z, 0.0)

    def test_remote_release_stops_every_module(self):
        spin_until(self.executor, lambda: False, 0.5, every=self.stream(ry=1.0))
        self.clear()

        def all_modules_stopped():
            return all(
                msgs and msgs[-1].twist.linear.x == 0.0 and msgs[-1].twist.angular.z == 0.0
                for msgs in self.module_cmds.values()
            )

        self.assertTrue(
            spin_until(self.executor, all_modules_stopped, TIMEOUT, every=self.stream())
        )

    def test_autonomy_without_navigation_is_a_safe_stop(self):
        self.clear()
        # S1 down with the sticks centred: no scan/map/nav available, so nothing may move
        got = spin_until(
            self.executor,
            lambda: self.last_status() == ('safe_stop', 'waiting_for_scan'),
            TIMEOUT,
            every=self.stream(btns=buttons(down=(S1,))),
        )
        self.assertTrue(got, f'last status: {self.last_status()}')
        self.assertEqual((self.cmd_vel[-1].linear.x, self.cmd_vel[-1].angular.z), (0.0, 0.0))

    def test_teleop_overrides_autonomy(self):
        self.clear()
        got = spin_until(
            self.executor,
            lambda: (
                self.last_status() == ('teleop_override', 'manual_override') and bool(self.cmd_vel)
            ),
            TIMEOUT,
            every=self.stream(ry=1.0, btns=buttons(down=(S1,))),
        )
        self.assertTrue(got, f'last status: {self.last_status()}')
        self.assertAlmostEqual(self.cmd_vel[-1].linear.x, SCALER['r_linear_vel'][1])

    def test_s1_up_returns_to_manual_mode(self):
        spin_until(self.executor, lambda: False, 0.3, every=self.stream(btns=buttons(down=(S1,))))
        self.clear()
        got = spin_until(
            self.executor,
            lambda: self.last_status() == ('teleop', 'manual_mode'),
            TIMEOUT,
            every=self.stream(),
        )
        self.assertTrue(got, f'last status: {self.last_status()}')


@launch_testing.post_shutdown_test()
class TestCoreLaunchShutdown(unittest.TestCase):
    def test_config_generation_succeeded(self, proc_info, generate_configs):
        launch_testing.asserts.assertExitCodes(proc_info, process=generate_configs)
