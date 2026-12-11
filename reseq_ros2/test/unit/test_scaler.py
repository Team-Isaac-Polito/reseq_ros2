"""Unit tests of the Scaler node logic.

The node is driven by calling remote_callback() directly. Publishers and service clients
are replaced by recording doubles, so the expected outputs are checked without a ROS
graph, a remote controller or any other node running.
"""

import pytest

from reseq_ros2.scaler import ControlMode, Scaler

from helpers import (
    BBLACK,
    BBLUE,
    BGREEN,
    BRED,
    BWHITE,
    S1,
    S2,
    S3,
    S4,
    S5,
    RecordingClient,
    RecordingPublisher,
    buttons,
    idle_buttons,
    load_description_config,
    remote,
)

CONSTS = load_description_config('mk2', 'scaler_consts.yaml')['scaler_consts']
MAX_LIN = CONSTS['r_linear_vel'][1]
MAX_INV_RADIUS = CONSTS['r_inverse_radius'][1]
MAX_ANG = CONSTS['r_angular_vel'][1]
ARM_SCALE = CONSTS['arm_input_scale']
ARM_DEADZONE = CONSTS['arm_input_deadzone']

PUBLISHERS = (
    'speed_pub',
    'arm_vel_pub',
    'lift_pub',
    'beak_pub',
    'led_pub',
    'torque_pub',
    'autonomy_pub',
)


def _list(values) -> str:
    return '[' + ','.join(str(float(v)) for v in values) + ']'


@pytest.fixture(scope='module')
def ros_args():
    # Same parameters the launch file passes from the mk2 YAML configuration
    return [
        '-p', f'scaler:r_linear_vel:={_list(CONSTS["r_linear_vel"])}',
        '-p', f'scaler:r_inverse_radius:={_list(CONSTS["r_inverse_radius"])}',
        '-p', f'scaler:r_angular_vel:={_list(CONSTS["r_angular_vel"])}',
        '-p', f'scaler:arm_input_scale:={float(ARM_SCALE)}',
        '-p', f'scaler:arm_input_deadzone:={float(ARM_DEADZONE)}',
        '-p', 'scaler:autonomy_state_period:=0.0',
    ]  # fmt: skip


@pytest.fixture
def scaler(ros_context):
    node = Scaler()
    for name in PUBLISHERS:
        setattr(node, name, RecordingPublisher())
    node.clients_by_service = {}
    for handler in node.handlers:
        if handler.client is not None:
            handler.client = RecordingClient()
            node.clients_by_service[handler.service] = handler.client
    yield node
    node.destroy_node()


def all_service_requests(node):
    return {srv: list(c.requests) for srv, c in node.clients_by_service.items() if c.requests}


def all_published(node):
    return {name: list(getattr(node, name).msgs) for name in PUBLISHERS}


def send(node, **kwargs):
    node.remote_callback(remote(**kwargs))


# --------------------------------------------------------------------------- scaling


class TestScale:
    @pytest.mark.parametrize(
        ('val', 'expected'), [(-1.0, -0.19), (0.0, 0.0), (1.0, 0.19), (0.5, 0.095)]
    )
    def test_maps_unit_range_onto_scaling_range(self, scaler, val, expected):
        assert scaler.scale(val, [-0.19, 0.19]) == pytest.approx(expected)

    def test_asymmetric_range(self, scaler):
        assert scaler.scale(-1.0, [0.0, 10.0]) == pytest.approx(0.0)
        assert scaler.scale(0.0, [0.0, 10.0]) == pytest.approx(5.0)


# --------------------------------------------------------------------------- traction


class TestTraction:
    def test_centered_stick_stops_the_robot(self, scaler):
        send(scaler)
        cmd = scaler.speed_pub.last
        assert cmd.linear.x == pytest.approx(0.0)
        assert cmd.angular.z == pytest.approx(0.0)

    def test_full_forward(self, scaler):
        send(scaler, ry=1.0)
        cmd = scaler.speed_pub.last
        assert cmd.linear.x == pytest.approx(MAX_LIN)
        assert cmd.angular.z == pytest.approx(0.0)

    def test_full_backward(self, scaler):
        send(scaler, ry=-1.0)
        cmd = scaler.speed_pub.last
        assert cmd.linear.x == pytest.approx(-MAX_LIN)
        assert cmd.angular.z == pytest.approx(0.0)

    def test_forward_turn_uses_curvature(self, scaler):
        # Stick X is right-positive, ROS yaw is left-positive: stick right turns right
        send(scaler, ry=1.0, rx=0.5)
        cmd = scaler.speed_pub.last
        assert cmd.linear.x == pytest.approx(MAX_LIN)
        # angular = curvature * linear velocity
        assert cmd.angular.z == pytest.approx(-0.5 * MAX_INV_RADIUS * MAX_LIN)

    def test_backward_turn_keeps_curvature_sign(self, scaler):
        # Same stick X while reversing: the path bends to the same side, so yaw rate flips
        send(scaler, ry=-1.0, rx=0.5)
        cmd = scaler.speed_pub.last
        assert cmd.linear.x == pytest.approx(-MAX_LIN)
        assert cmd.angular.z == pytest.approx(0.5 * MAX_INV_RADIUS * MAX_LIN)

    @pytest.mark.parametrize('rx', [1.0, -1.0])
    def test_turn_in_place_when_linear_input_in_deadzone(self, scaler, rx):
        send(scaler, ry=0.05, rx=rx)
        cmd = scaler.speed_pub.last
        assert cmd.linear.x == pytest.approx(0.0)
        # Stick right (rx > 0) spins clockwise (negative yaw)
        assert cmd.angular.z == pytest.approx(-rx * MAX_ANG)

    def test_small_turn_input_is_not_a_spin(self, scaler):
        send(scaler, ry=0.0, rx=0.05)
        cmd = scaler.speed_pub.last
        assert cmd.linear.x == pytest.approx(0.0)
        assert cmd.angular.z == pytest.approx(0.0)

    @pytest.mark.parametrize('ry', [-1.0, -0.6, -0.1, 0.0, 0.1, 0.6, 1.0])
    @pytest.mark.parametrize('rx', [-1.0, -0.3, 0.0, 0.3, 1.0])
    def test_commands_stay_within_limits(self, scaler, rx, ry):
        send(scaler, ry=ry, rx=rx)
        cmd = scaler.speed_pub.last
        assert abs(cmd.linear.x) <= MAX_LIN + 1e-9
        assert abs(cmd.angular.z) <= max(MAX_ANG, MAX_INV_RADIUS * MAX_LIN) + 1e-9

    def test_pivot_mode_only_rotates(self, scaler):
        scaler.control_mode = ControlMode.PIVOT
        send(scaler, ry=1.0, rx=-0.5)
        cmd = scaler.speed_pub.last
        assert cmd.linear.x == pytest.approx(0.0)
        assert cmd.angular.z == pytest.approx(0.5 * MAX_ANG)

    def test_publishes_one_command_per_remote_message(self, scaler):
        for _ in range(3):
            send(scaler, ry=0.3)
        assert len(scaler.speed_pub.msgs) == 3


# --------------------------------------------------------------------------- arm


class TestArmInput:
    def test_inputs_inside_deadzone_are_zero(self, scaler):
        send(scaler, lx=ARM_DEADZONE, ly=-ARM_DEADZONE, lz=ARM_DEADZONE / 2)
        vel = scaler.arm_vel_pub.last
        assert (vel.x, vel.y, vel.z) == (0.0, 0.0, 0.0)

    def test_full_stick_reaches_input_scale(self, scaler):
        send(scaler, ly=1.0, lz=-1.0)
        vel = scaler.arm_vel_pub.last
        assert vel.x == pytest.approx(ARM_SCALE)
        assert vel.z == pytest.approx(-ARM_SCALE)

    def test_screen_x_is_mapped_to_arm_minus_y(self, scaler):
        # Pushing right on the app joystick must move the arm to the right (-Y)
        send(scaler, lx=1.0)
        assert scaler.arm_vel_pub.last.y == pytest.approx(-ARM_SCALE)

    def test_scaling_is_continuous_at_deadzone_edge(self, scaler):
        assert scaler.scale_arm_input(ARM_DEADZONE + 1e-6) == pytest.approx(0.0, abs=1e-4)

    def test_output_is_clamped(self, scaler):
        scaler.arm_input_scale = 5.0
        assert scaler.scale_arm_input(1.0) == pytest.approx(1.0)
        assert scaler.scale_arm_input(-1.0) == pytest.approx(-1.0)


# --------------------------------------------------------------------------- buttons


class TestButtons:
    def test_idle_remote_calls_no_service(self, scaler):
        send(scaler)
        send(scaler)
        assert all_service_requests(scaler) == {}
        assert scaler.beak_pub.msgs == []
        assert scaler.led_pub.msgs == []

    def test_holding_blue_switches_to_pivot(self, scaler):
        send(scaler, btns=buttons(pressed=(BBLUE,)))
        assert scaler.clients_by_service['/ftl_controller/enable'].last.data is False
        assert scaler.clients_by_service['/pivot_controller/enable'].last.data is True
        assert scaler.control_mode == ControlMode.PIVOT

        send(scaler)  # release
        assert scaler.clients_by_service['/ftl_controller/enable'].last.data is True
        assert scaler.clients_by_service['/pivot_controller/enable'].last.data is False
        assert scaler.control_mode == ControlMode.FTL

    def test_pivot_on_head_only_while_pivoting(self, scaler):
        client = scaler.clients_by_service['/pivot_controller/pivot_on_head']
        send(scaler, btns=buttons(down=(S5,)))  # not pivoting: ignored
        send(scaler, btns=buttons(down=(S5,), pressed=(BBLUE,)))  # S5 unchanged
        assert client.requests == []

        send(scaler, btns=buttons(pressed=(BBLUE,)))  # S5 up while pivoting
        send(scaler, btns=buttons(down=(S5,), pressed=(BBLUE,)))  # S5 down while pivoting
        assert [r.data for r in client.requests] == [True, False]
        send(scaler)  # BBLUE released and S5 up together: no longer pivoting
        assert len(client.requests) == 2

    def test_s4_switches_arm_mode(self, scaler):
        client = scaler.clients_by_service['/cartesian_arm_controller/switch_vel']
        send(scaler, btns=buttons(down=(S4,)))
        send(scaler)
        # Switch down = rotation mode (False), up = linear mode (True)
        assert [r.data for r in client.requests] == [False, True]

    def test_green_press_homes_arm_once(self, scaler):
        client = scaler.clients_by_service['/cartesian_arm_controller/go_home']
        send(scaler, btns=buttons(pressed=(BGREEN,)))
        send(scaler, btns=buttons(pressed=(BGREEN,)))  # still held
        send(scaler)  # release
        assert len(client.requests) == 1

    def test_black_press_toggles_beak(self, scaler):
        for _ in range(2):
            send(scaler, btns=buttons(pressed=(BBLACK,)))
            send(scaler)
        assert [m.data.tolist() for m in scaler.beak_pub.msgs] == [
            [scaler.beak_open_position],
            [scaler.beak_closed_position],
        ]

    def test_white_press_toggles_led(self, scaler):
        for _ in range(2):
            send(scaler, btns=buttons(pressed=(BWHITE,)))
            send(scaler)
        assert [m.data.tolist() for m in scaler.led_pub.msgs] == [
            [float(scaler.led_on_brightness)],
            [0.0],
        ]

    def test_red_button_triggers_no_action(self, scaler):
        send(scaler)
        before = {name: len(msgs) for name, msgs in all_published(scaler).items()}
        autonomy_before = scaler.autonomy_enabled

        for _ in range(3):
            send(scaler, btns=buttons(pressed=(BRED,)))
            send(scaler)

        after = {name: len(msgs) for name, msgs in all_published(scaler).items()}
        # Only the continuous streams (traction, arm) keep publishing
        changed = {name for name in PUBLISHERS if after[name] != before[name]}
        assert changed == {'speed_pub', 'arm_vel_pub'}
        assert all_service_requests(scaler) == {}
        assert scaler.autonomy_enabled == autonomy_before

    def test_no_handler_is_bound_to_red_button(self, scaler):
        assert [h.name for h in scaler.handlers if h.button == BRED] == []


# --------------------------------------------------------------------------- autonomy


class TestAutonomySwitch:
    def test_first_message_applies_s1_down(self, scaler):
        send(scaler, btns=buttons(down=(S1,)))
        assert scaler.autonomy_enabled is True
        assert [m.data for m in scaler.autonomy_pub.msgs] == [True]

    def test_first_message_applies_s1_up(self, scaler):
        # Even without an edge, the OFF state is published so subscribers are in sync
        send(scaler)
        assert scaler.autonomy_enabled is False
        assert [m.data for m in scaler.autonomy_pub.msgs] == [False]

    def test_follows_s1_transitions(self, scaler):
        sequence = [False, True, True, False, True]
        for s1 in sequence:
            send(scaler, btns=buttons(down=(S1,) if s1 else ()))
        assert [m.data for m in scaler.autonomy_pub.msgs] == [False, True, False, True]
        assert scaler.autonomy_enabled is True

    def test_unchanged_s1_is_not_republished(self, scaler):
        for _ in range(5):
            send(scaler, btns=buttons(down=(S1,)))
        assert len(scaler.autonomy_pub.msgs) == 1

    def test_other_inputs_do_not_change_autonomy(self, scaler):
        send(scaler, btns=buttons(down=(S1,)))
        for btns in (
            buttons(down=(S1, S2, S3, S4, S5)),
            buttons(down=(S1,), pressed=(BRED, BGREEN, BBLACK, BWHITE, BBLUE)),
            buttons(down=(S1,)),
        ):
            send(scaler, ry=1.0, btns=btns)
        assert scaler.autonomy_enabled is True
        assert len(scaler.autonomy_pub.msgs) == 1

    def test_restart_resynchronises_with_switch(self, scaler, ros_context):
        send(scaler, btns=buttons(down=(S1,)))
        assert scaler.autonomy_enabled is True

        # A freshly started node starts disabled, then syncs to S1 on the first packet
        restarted = Scaler()
        restarted.autonomy_pub = RecordingPublisher()
        try:
            assert restarted.autonomy_enabled is False
            restarted.handle_autonomy_switch(buttons(down=(S1,)))
            assert restarted.autonomy_enabled is True
            assert [m.data for m in restarted.autonomy_pub.msgs] == [True]
        finally:
            restarted.destroy_node()

    def test_service_request_holds_until_s1_moves(self, scaler):
        from std_srvs.srv import SetBool

        send(scaler)  # S1 up -> OFF
        response = scaler.handle_autonomy_enable(SetBool.Request(data=True), SetBool.Response())
        assert response.success
        assert scaler.autonomy_enabled is True

        send(scaler)  # S1 not moved: the request holds
        assert scaler.autonomy_enabled is True

        send(scaler, btns=buttons(down=(S1,)))
        send(scaler)  # S1 moved back up: the switch wins
        assert scaler.autonomy_enabled is False
        assert scaler.autonomy_pub.last.data is False

    def test_periodic_state_publication(self, scaler):
        send(scaler, btns=buttons(down=(S1,)))
        scaler.autonomy_pub.clear()
        scaler.publish_autonomy_state()
        assert [m.data for m in scaler.autonomy_pub.msgs] == [True]


# --------------------------------------------------------------------------- lifting


class TestJointLift:
    def test_no_lift_command_without_switch(self, scaler):
        send(scaler, rz=0.8)
        assert scaler.lift_pub.msgs == []

    @pytest.mark.parametrize(('switch', 'lift_type'), [(S2, 1.0), (S3, 2.0)])
    def test_switch_selects_the_lifted_joint(self, scaler, switch, lift_type):
        send(scaler, rz=-0.4, btns=buttons(down=(switch,)))
        assert len(scaler.lift_pub.msgs) == 1
        msg = scaler.lift_pub.last
        assert msg.x == pytest.approx(-0.4)
        assert msg.z == lift_type

    def test_both_switches_lift_both_joints(self, scaler):
        send(scaler, rz=0.3, btns=buttons(down=(S2, S3)))
        assert [m.z for m in scaler.lift_pub.msgs] == [1.0, 2.0]
        assert all(m.x == pytest.approx(0.3) for m in scaler.lift_pub.msgs)


class TestTorqueSwitches:
    def test_first_message_sends_current_state(self, scaler):
        send(scaler)
        assert [m.data.tolist() for m in scaler.torque_pub.msgs] == [[0.0, 0.0]]

    def test_follows_switch_changes_only(self, scaler):
        send(scaler)
        send(scaler, btns=buttons(down=(S2,)))
        send(scaler, btns=buttons(down=(S2,)))
        send(scaler, btns=buttons(down=(S2, S3)))
        send(scaler)
        assert [m.data.tolist() for m in scaler.torque_pub.msgs] == [
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [0.0, 0.0],
        ]


# --------------------------------------------------------------------------- robustness


class TestMalformedInput:
    @pytest.mark.parametrize('n_buttons', [0, 3, 9])
    def test_short_button_array_is_ignored(self, scaler, n_buttons):
        send(scaler, ry=1.0, btns=idle_buttons()[:n_buttons])
        assert all(msgs == [] for msgs in all_published(scaler).values())
        assert all_service_requests(scaler) == {}

    def test_valid_message_after_malformed_one_is_processed(self, scaler):
        send(scaler, ry=1.0, btns=[])
        send(scaler, ry=1.0)
        assert scaler.speed_pub.last.linear.x == pytest.approx(MAX_LIN)
