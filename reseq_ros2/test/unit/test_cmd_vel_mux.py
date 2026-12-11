"""Unit tests of the teleop / autonomy command arbitration in cmd_vel_mux."""

import pytest
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from std_msgs.msg import Bool

from reseq_ros2.cmd_vel_mux import CmdVelMux

from helpers import RecordingPublisher


@pytest.fixture
def mux(ros_context):
    node = CmdVelMux()
    node.output_pub = RecordingPublisher()
    node.status_pub = RecordingPublisher()
    node.health_pub = RecordingPublisher()
    yield node
    node.destroy_node()


def twist(v: float = 0.0, w: float = 0.0) -> Twist:
    msg = Twist()
    msg.linear.x = float(v)
    msg.angular.z = float(w)
    return msg


def ago(node, seconds: float):
    return node.get_clock().now() - Duration(seconds=seconds)


def make_autonomy_ready(node):
    node.autonomy_callback(Bool(data=True))
    node.last_scan_time = node.get_clock().now()
    node.last_map_time = node.get_clock().now()
    node.nav_callback(twist(0.1, 0.2))


def step(node):
    node.publish_command()
    return node.output_pub.last, node.status_pub.last.data, node.health_pub.last.data


class TestArbitration:
    def test_teleop_passes_through_when_autonomy_is_off(self, mux):
        mux.teleop_callback(twist(0.19, 0.0))
        mux.nav_callback(twist(0.05, 0.0))
        cmd, source, health = step(mux)
        assert cmd.linear.x == pytest.approx(0.19)
        assert (source, health) == ('teleop', 'manual_mode')

    def test_nav_drives_when_autonomy_is_healthy(self, mux):
        make_autonomy_ready(mux)
        cmd, source, health = step(mux)
        assert (cmd.linear.x, cmd.angular.z) == pytest.approx((0.1, 0.2))
        assert (source, health) == ('autonomy', 'autonomy_ok')

    def test_teleop_overrides_autonomy(self, mux):
        make_autonomy_ready(mux)
        mux.teleop_callback(twist(-0.19, 0.0))
        cmd, source, _ = step(mux)
        assert cmd.linear.x == pytest.approx(-0.19)
        assert source == 'teleop_override'

    def test_teleop_below_deadband_does_not_override(self, mux):
        make_autonomy_ready(mux)
        mux.teleop_callback(twist(0.05, 0.05))
        _, source, _ = step(mux)
        assert source == 'autonomy'

    def test_override_expires(self, mux):
        make_autonomy_ready(mux)
        mux.teleop_callback(twist(0.19, 0.0))
        mux.last_teleop_time = ago(mux, mux.teleop_override_timeout + 0.1)
        _, source, _ = step(mux)
        assert source == 'autonomy'

    def test_switching_autonomy_off_returns_control_to_teleop(self, mux):
        make_autonomy_ready(mux)
        mux.teleop_callback(twist(0.0, 0.0))
        mux.autonomy_callback(Bool(data=False))
        cmd, source, _ = step(mux)
        assert source == 'teleop'
        assert (cmd.linear.x, cmd.angular.z) == (0.0, 0.0)


class TestSafeStop:
    @pytest.mark.parametrize(
        ('break_it', 'reason'),
        [
            (lambda n: setattr(n, 'last_scan_time', None), 'waiting_for_scan'),
            (lambda n: setattr(n, 'last_scan_time', ago(n, 10.0)), 'waiting_for_scan'),
            (lambda n: setattr(n, 'last_map_time', None), 'waiting_for_map'),
            (lambda n: setattr(n, 'last_map_time', ago(n, 10.0)), 'waiting_for_map'),
            (lambda n: setattr(n, 'last_nav_time', ago(n, 10.0)), 'stale_nav_command'),
            (lambda n: setattr(n, 'last_nav_time', None), 'stale_nav_command'),
        ],
    )
    def test_unhealthy_autonomy_stops_the_robot(self, mux, break_it, reason):
        make_autonomy_ready(mux)
        mux.teleop_callback(twist(0.0, 0.0))
        break_it(mux)
        cmd, source, health = step(mux)
        assert (cmd.linear.x, cmd.angular.z) == (0.0, 0.0)
        assert (source, health) == ('safe_stop', reason)

    def test_publishes_every_cycle(self, mux):
        for _ in range(4):
            mux.publish_command()
        assert len(mux.output_pub.msgs) == 4
        assert len(mux.status_pub.msgs) == 4
