"""The arm gate: decides whether our joint velocity command may reach the arm."""

from .limits import too_old


def gate_reason(task_active, joint_received, camera_received, now, cfg, needs_camera,
                other_publishers, joystick_active):
    """Return 'open', or the reason the gate is closed.

    Only one source may command the arm: other_publishers counts publishers on the arm
    command topic besides us. A moving joystick also closes the gate.
    """
    if not task_active:
        return 'idle'
    if other_publishers > 0:
        return 'another_arm_command_source'
    if joystick_active:
        return 'manual_override'
    if too_old(joint_received, now, cfg['joint_max_age_s']):
        return 'joint_states_stale'
    if needs_camera and too_old(camera_received, now, cfg['camera_max_age_s']):
        return 'camera_stale'
    return 'open'


def gated_velocity(reason, velocity, zero):
    """The velocity to publish: the real one only when the gate is open."""
    if reason == 'open':
        return velocity
    return zero
