"""Default ROS parameters of the arm manager. Override them in the launch file."""

from pathlib import Path

DEFAULTS = {
    'api_port': 8766,

    # Topics
    'camera_topic': '/realsense/color/image_raw',
    'joint_topic': '/joint_states',
    'arm_command_topic': '/joint_group_velocity_controller/commands',
    'beak_command_topic': '/beak_controller/commands',
    # The team's Cartesian controller listens here; any message while a task runs
    # means a person is driving the arm, so the task stops.
    'joystick_topic': '/mk2_arm_vel_scaled',
    'traction_status_topic': '/traction/status',
    'status_topic': '/arm_autonomy/status',

    # How old data may be before a task stops (seconds).
    'joint_max_age_s': 1.0,
    'camera_max_age_s': 3.0,

    # Model timing
    'model_timeout_s': 20.0,
    # A new image is used only after the arm has been still for this long (sim time).
    'settle_time_s': 0.4,
    # The reply may be this old when it arrives (wall time); later replies are dropped.
    'prediction_max_age_s': 30.0,

    # Step limits. The tool tip moves at most this far per model answer.
    'max_step_translation_m': 0.02,
    'max_step_rotation_rad': 0.10,
    # A model answer is split: at most this many chunk rows are summed into one move.
    'chunk_rows_executed': 4,
    # Many rejected moves in a row mean the model keeps asking for impossible moves.
    'max_rejected_moves': 5,
    # A task ends after this many executed steps.
    'max_steps': 60,

    # Arm servo. Speeds are kept well below the joint limits (2 and 1 rad/s).
    'max_joint_speed': 0.6,
    'servo_gain': 3.0,
    'servo_rate_hz': 20.0,
    # A step is done when every joint is within this of its target (radians).
    'joint_tolerance_rad': 0.01,
    # A step fails when the joints do not get closer for this long (sim time).
    'stuck_timeout_s': 4.0,
    'step_timeout_s': 12.0,
    # Moving to a start pose or stowing may be long.
    'goto_timeout_s': 40.0,
    # Largest joint change allowed in one step (radians). Bigger means an IK jump.
    'max_joint_jump_rad': 0.8,
    # Stay this far from joint limits when planning (radians).
    'joint_margin_rad': 0.03,
    # Damped least squares weights, tried in this order.
    'ik_dampings': [0.05, 0.01],
    'ik_iterations': 60,
    # A step may end this far from the wanted pose; the next step starts from the real pose.
    'ik_tolerance_m': 0.004,
    'ik_tolerance_rad': 0.03,
    # ... or this fraction of the step size, whichever is larger.
    'ik_residual_fraction': 0.3,
    # If a step has no joint solution, try it again at these fractions of its size.
    'step_shrink_factors': [1.0, 0.5, 0.25],

    # Workspace box of the tool reference point in arm_base_link (x forward, y left, z up),
    # metres. z low: the floor is 0.061 m below the arm base. The reference point is 0.35 m
    # ahead of the beak along the tool, so with the beak at the 60 cm rail and nose up the
    # point is far past the wall: the upper limits only keep it from running away.
    'workspace_low': [0.0, -0.45, -0.03],
    'workspace_high': [1.00, 0.45, 1.00],

    'record_directory': str(Path.home() / '.local/state/reseq/arm'),
}

# Touch needs about 5 mm at the beak, 0.35 m ahead of the reference point of the commands, so
# its steps are solved and servoed more tightly (the defaults above leave 4 mm and 0.03 rad
# per step, which is 10 mm at the beak, and 0.01 rad on every joint). Inspect keeps the
# defaults. The manager applies these when a task starts.
TOUCH_PRECISION = {
    'ik_tolerance_m': 0.001,
    'ik_tolerance_rad': 0.005,
    'ik_residual_fraction': 0.1,
    'joint_tolerance_rad': 0.003,
}
