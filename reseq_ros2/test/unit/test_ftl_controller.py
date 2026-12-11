"""Unit tests of the follow-the-leader (FTL) traction controller.

The time step is fixed and publishers are replaced by recording doubles, so the
controller is exercised deterministically by calling its callbacks directly.
"""

from math import pi

import pytest
from geometry_msgs.msg import Twist, Vector3
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool

from reseq_ros2.ftl_controller import PITCH_LIMIT, YAW_LIMIT, FtlController

from helpers import RecordingPublisher, load_description_config

CONSTS = load_description_config('mk2', 'ftl_controller_consts.yaml')['ftl_controller_consts']
SCALER = load_description_config('mk2', 'scaler_consts.yaml')['scaler_consts']
MAX_LIN = SCALER['r_linear_vel'][1]
MAX_INV_RADIUS = SCALER['r_inverse_radius'][1]
A, B = CONSTS['a'], CONSTS['b']
MODULES = [0x21, 0x22, 0x23]
DT = 0.05


@pytest.fixture(scope='module')
def ros_args():
    return [
        '-p', f'ftl_controller:a:={float(A)}',
        '-p', f'ftl_controller:b:={float(B)}',
        '-p', f'ftl_controller:modules:=[{",".join(str(m) for m in MODULES)}]',
    ]  # fmt: skip


@pytest.fixture
def ftl(ros_context):
    node = FtlController()
    node.controller_pubs = [RecordingPublisher() for _ in node.controller_pubs]
    node.yaw_pubs = [RecordingPublisher() for _ in node.yaw_pubs]
    node.pitch_pubs = [RecordingPublisher() for _ in node.pitch_pubs]
    node._compute_dt = lambda: DT
    yield node
    node.destroy_node()


def twist(v: float = 0.0, w: float = 0.0) -> Twist:
    msg = Twist()
    msg.linear.x = float(v)
    msg.angular.z = float(w)
    return msg


def drive(node, v, w, steps):
    for _ in range(steps):
        node.remote_callback(twist(v, w))


def last_module_twists(node):
    return [pub.last.twist for pub in node.controller_pubs]


def last_yaw_commands(node):
    return [pub.last.data[0] if pub.last else 0.0 for pub in node.yaw_pubs]


def last_pitch_commands(node):
    return [pub.last.data[0] for pub in node.pitch_pubs]


class TestSetup:
    def test_publishers_match_the_module_chain(self, ftl):
        assert ftl.n_mod == 3
        assert ftl.n_joints == 2
        assert ftl.module_spacing == pytest.approx(A + B)
        assert len(ftl.controller_pubs) == 3
        assert len(ftl.yaw_pubs) == 2
        assert len(ftl.pitch_pubs) == 2


class TestKinematics:
    def test_straight_chain_propagates_velocity(self, ftl):
        assert ftl.kinematic(0.2, 0.0, 0.0) == pytest.approx((0.2, 0.0))
        assert ftl.kinematic(-0.2, 0.0, 0.0, reverse=True) == pytest.approx((-0.2, 0.0))

    def test_follower_of_a_spinning_straight_chain(self, ftl):
        # The head spins about its centre, its rear hinge is b behind it and the
        # follower's centre a behind the hinge: the hinge only moves sideways, so the
        # follower has no forward speed and counter-rotates by b/a
        v, w = ftl.kinematic(0.0, 1.0, 0.0)
        assert v == pytest.approx(0.0)
        assert w == pytest.approx(-B / A)

    def test_bent_joint_converts_rotation_into_linear_speed(self, ftl):
        # Follower turned +90 deg (URDF yaw): the hinge moving to the head's right
        # is straight behind the follower, so it is pushed backward at b * w
        v, _ = ftl.kinematic(0.0, 1.0, pi / 2)
        assert v == pytest.approx(-B)


class TestInterpolation:
    def test_clamps_outside_buffer_and_interpolates_inside(self, ftl):
        ftl._dist.clear()
        ftl._heading.clear()
        ftl._dist.extend([0.0, 1.0, 2.0])
        ftl._heading.extend([0.0, 0.5, 1.5])
        assert ftl._interp_heading(-1.0) == pytest.approx(0.0)
        assert ftl._interp_heading(3.0) == pytest.approx(1.5)
        assert ftl._interp_heading(0.5) == pytest.approx(0.25)
        assert ftl._interp_heading(1.5) == pytest.approx(1.0)

    def test_empty_buffer_returns_zero(self, ftl):
        ftl._dist.clear()
        ftl._heading.clear()
        assert ftl._interp_heading(1.0) == 0.0


class TestStraightDriving:
    @pytest.mark.parametrize('v', [0.19, -0.19])
    def test_every_module_gets_the_same_speed(self, ftl, v):
        drive(ftl, v, 0.0, steps=20)
        for module in last_module_twists(ftl):
            assert module.linear.x == pytest.approx(v)
            assert module.angular.z == pytest.approx(0.0, abs=1e-9)
        assert last_yaw_commands(ftl) == pytest.approx([0.0, 0.0], abs=1e-9)

    def test_stop_command_stops_every_module(self, ftl):
        drive(ftl, 0.19, 0.0, steps=10)
        drive(ftl, 0.0, 0.0, steps=1)
        for module in last_module_twists(ftl):
            assert module.linear.x == pytest.approx(0.0)
            assert module.angular.z == pytest.approx(0.0)

    def test_stop_does_not_move_the_joints(self, ftl):
        drive(ftl, 0.0, 0.0, steps=10)
        assert all(pub.msgs == [] for pub in ftl.yaw_pubs)


class TestTurning:
    @pytest.mark.parametrize('w', [0.5, -0.5])
    def test_followers_bend_towards_the_turn(self, ftl, w):
        drive(ftl, 0.19, w, steps=80)
        yaw = last_yaw_commands(ftl)
        # URDF yaw is the rear module relative to the front one: a left turn (w > 0)
        # leaves the followers pointing right of the module ahead, so yaw is negative
        assert all(y * w < 0 for y in yaw), yaw
        assert all(abs(y) <= YAW_LIMIT + 1e-9 for y in yaw)

    def test_head_receives_the_commanded_twist(self, ftl):
        drive(ftl, 0.19, 0.4, steps=30)
        head = ftl.controller_pubs[0].last.twist
        assert head.linear.x == pytest.approx(0.19)
        assert head.angular.z == pytest.approx(0.4)

    def test_yaw_commands_are_rate_limited(self, ftl):
        previous = [0.0] * ftl.n_joints
        for _ in range(60):
            ftl.remote_callback(twist(0.19, 2.0))
            current = list(ftl.yaw_commands)
            for before, after in zip(previous, current):
                assert abs(after - before) <= ftl.joint_vel_limit * DT + 1e-9
            previous = current

    @pytest.mark.parametrize('direction', [1.0, -1.0])
    def test_tightest_teleop_turn_saturates_at_joint_limit(self, ftl, direction):
        # Full speed with full stick: the sharpest turn the scaler can command
        w = direction * MAX_INV_RADIUS * MAX_LIN
        drive(ftl, MAX_LIN, w, steps=400)
        assert all(abs(y) <= YAW_LIMIT + 1e-9 for y in ftl.yaw_commands)
        assert ftl.yaw_commands == pytest.approx([-direction * YAW_LIMIT] * 2, abs=1e-3)

    @pytest.mark.parametrize('w', [1.0, -1.0])
    def test_pure_rotation_bends_joints_like_a_turn(self, ftl, w):
        drive(ftl, 0.0, w, steps=100)
        assert all(y * w < 0 for y in ftl.yaw_commands), ftl.yaw_commands
        assert all(abs(y) <= YAW_LIMIT + 1e-9 for y in ftl.yaw_commands)

    def test_reversing_publishes_to_every_module(self, ftl):
        drive(ftl, 0.19, 0.3, steps=30)
        for pub in ftl.controller_pubs:
            pub.clear()
        drive(ftl, -0.19, 0.0, steps=5)
        assert all(len(pub.msgs) == 5 for pub in ftl.controller_pubs)
        # The physical tail now leads and receives the raw command
        assert ftl.controller_pubs[-1].last.twist.linear.x == pytest.approx(-0.19)


class TestEnable:
    def test_disable_stops_all_modules_and_ignores_commands(self, ftl):
        drive(ftl, 0.19, 0.0, steps=5)
        for pub in ftl.controller_pubs:
            pub.clear()

        response = ftl.handle_enable(SetBool.Request(data=False), SetBool.Response())
        assert response.success
        assert all(len(pub.msgs) == 1 for pub in ftl.controller_pubs)
        assert all(pub.last.twist.linear.x == 0.0 for pub in ftl.controller_pubs)

        drive(ftl, 0.19, 0.0, steps=5)
        assert all(len(pub.msgs) == 1 for pub in ftl.controller_pubs)

    def test_re_enable_resumes_driving(self, ftl):
        ftl.handle_enable(SetBool.Request(data=False), SetBool.Response())
        ftl.handle_enable(SetBool.Request(data=True), SetBool.Response())
        drive(ftl, 0.19, 0.0, steps=1)
        assert ftl.controller_pubs[0].last.twist.linear.x == pytest.approx(0.19)


class TestLift:
    @pytest.mark.parametrize(('lift_type', 'expected'), [(1.0, [0.5, 0.0]), (2.0, [0.0, 0.5])])
    def test_manual_lift_selects_joint(self, ftl, lift_type, expected):
        ftl._manual_lift_cb(Vector3(x=0.5, y=0.0, z=lift_type))
        assert last_pitch_commands(ftl) == pytest.approx(expected)

    def test_manual_lift_is_clamped(self, ftl):
        ftl._manual_lift_cb(Vector3(x=10.0, y=0.0, z=1.0))
        assert last_pitch_commands(ftl)[0] == pytest.approx(PITCH_LIMIT)
        ftl._manual_lift_cb(Vector3(x=-10.0, y=0.0, z=2.0))
        assert last_pitch_commands(ftl)[1] == pytest.approx(-PITCH_LIMIT)

    def test_unknown_lift_type_releases_manual_lift(self, ftl):
        ftl._manual_lift_cb(Vector3(x=0.5, y=0.0, z=1.0))
        ftl._manual_lift_cb(Vector3(x=0.5, y=0.0, z=0.0))
        assert last_pitch_commands(ftl) == pytest.approx([0.0, 0.0])

    def test_automatic_lift_decreases_towards_the_tail(self, ftl):
        ftl._lift_cb(Float64MultiArray(data=[0.4]))
        assert last_pitch_commands(ftl) == pytest.approx([0.4, 0.2])

    def test_empty_automatic_lift_keeps_previous_value(self, ftl):
        ftl._lift_cb(Float64MultiArray(data=[0.4]))
        ftl._lift_cb(Float64MultiArray(data=[]))
        assert last_pitch_commands(ftl) == pytest.approx([0.4, 0.2])

    def test_manual_and_automatic_lift_add_up_within_limits(self, ftl):
        ftl._lift_cb(Float64MultiArray(data=[1.0]))
        ftl._manual_lift_cb(Vector3(x=1.0, y=0.0, z=1.0))
        assert last_pitch_commands(ftl) == pytest.approx([PITCH_LIMIT, 0.5])
