"""Arm manager: task lifecycle and the tools of the local API.

Every tick (see driver.py) the manager handles API requests, supervises the active task,
steps its phase machine and publishes the gated joint velocity.
"""

import base64
import io
import json
import queue
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

from .core import INSTRUCTIONS, finite
from .driver import TaskDriver, build_policy
from .parameters import DEFAULTS, TOUCH_PRECISION
from .record import TaskRecord
from .touch_guard import TouchGuard

TRACTION_MAX_SPEED = 0.02
TRACTION_STATUS_MAX_AGE_S = 3.0


class Manager(TaskDriver):

    # ---- Starting tasks ----

    def _traction_problem(self):
        """Why traction blocks the arm, or None. No traction status means no blocker."""
        status = self.traction_status
        age = self.age('traction')
        if status is None or age is None or age > TRACTION_STATUS_MAX_AGE_S:
            return None
        if status.get('active_task') is not None:
            return 'traction_task_running'
        velocity = status.get('velocity') or {}
        for key in ('linear_x', 'angular_z'):
            value = velocity.get(key)
            if value is not None and abs(value) > TRACTION_MAX_SPEED:
                return 'base_is_moving'
        return None

    def _check_can_start(self, needs_camera):
        problems = []
        if self.arm is None:
            problems.append('arm_model_missing')
        if self.joint_vector() is None:
            problems.append('joint_states_missing')
        if needs_camera and self.age('camera') is None:
            problems.append('camera_missing')
        if self.other_command_publishers() > 0:
            problems.append('another_arm_command_source')
        traction = self._traction_problem()
        if traction:
            problems.append(traction)
        if problems:
            raise ValueError('Not ready: ' + ', '.join(problems))

    def _open_record(self, task):
        directory = Path(self.cfg['record_directory']).expanduser() / 'tasks' / task.id
        self.record = TaskRecord(directory)
        self.record.event('task_started', task.view(self.sim_seconds()))

    def _handle_requests(self):
        """Run up to 8 queued API tool calls on the ROS thread."""
        for _ in range(8):
            try:
                name, arguments, future = self.requests.get_nowait()
            except queue.Empty:
                return
            if not future.set_running_or_notify_cancel():
                continue
            try:
                tool = getattr(self, 'tool_' + name, None)
                if tool is None:
                    raise ValueError('Unknown tool')
                future.set_result(tool(**arguments))
            except Exception as exc:  # noqa: BLE001 - any tool error becomes a reply
                future.set_result({'error': str(exc)})

    # ---- Tools (called through the local API) ----

    def tool_start_policy_task(self, task, model, timeout_s=300.0, max_steps=None,
                               instruction=None, **options):
        """Start a model, expert or still policy on 'inspect' or 'touch'.

        options: url, image_variant, orientation, frame, vlm_model (see policies.py) and
        goal_tip (a 4x4 pose, arm_base_link) for the scripted expert.
        """
        if task not in INSTRUCTIONS:
            raise ValueError('task must be inspect or touch')
        if instruction is None:
            instruction = INSTRUCTIONS[task]
        if max_steps is None:
            max_steps = self.cfg['max_steps']
        self._check_can_start(needs_camera=True)
        # Touch is solved more tightly than Inspect (the planner and servo read this dict).
        for key, value in TOUCH_PRECISION.items():
            self.cfg[key] = value if task == 'touch' else DEFAULTS[key]
        arguments = dict(options, task=task, model=model, instruction=instruction,
                         max_steps=int(max_steps))
        # Build the policy first: a bad argument must not leave a half started task.
        policy = build_policy(arguments, self.cfg)
        started = self.tasks.start('policy', _printable(arguments), timeout_s)
        self.policy = policy
        self.guard = TouchGuard() if task == 'touch' and options.get('touch_guard') else None
        self._open_record(started)
        self.model_errors = 0
        self.publish_beak_open()
        self._set_phase('observe')
        return started.view(self.sim_seconds())

    def tool_goto_joints(self, q=None, timeout_s=60.0):
        """Servo the arm joints to q (6 values). Without q, go to the stowed pose."""
        self._check_can_start(needs_camera=False)
        target = self._validated_joints(q)
        started = self.tasks.start('goto_joints', {'q': [float(v) for v in target]}, timeout_s)
        self._open_record(started)
        self._begin_move(target)
        return started.view(self.sim_seconds())

    def _validated_joints(self, q):
        count = len(self.arm.joint_names)
        if q is None:
            return np.zeros(count)
        if len(q) != count:
            raise ValueError(f'q needs {count} values')
        target = np.array([finite(v, 'q') for v in q])
        margin = self.cfg['joint_margin_rad']
        too_low = np.any(target < self.arm.tip.lower - 1e-9)
        too_high = np.any(target > self.arm.tip.upper + 1e-9)
        if too_low or too_high:
            raise ValueError('q is outside the joint limits')
        return np.clip(target, self.arm.tip.lower + 0 * margin, self.arm.tip.upper)

    def tool_get_task(self, task_id):
        task = self.tasks.items.get(task_id)
        if task is None:
            raise ValueError('Unknown task_id')
        return task.view(self.sim_seconds())

    def tool_cancel_task(self, task_id):
        task = self.tasks.items.get(task_id)
        if task is None:
            raise ValueError('Unknown task_id')
        if self.tasks.active is task:
            self._finish('cancelled', 'Requested by client')
        return task.view(self.sim_seconds())

    def tool_stop(self):
        task_id = None
        if self.tasks.active is not None:
            task_id = self.tasks.active.id
        self._finish('cancelled', 'Autonomous stop requested')
        return {'stopped': True, 'task_id': task_id, 'scope': 'arm'}

    def tool_get_state(self):
        return self.state()

    def tool_get_eef(self):
        """Joint angles, tip pose and camera pose in arm_base_link (for the evaluator)."""
        q = self.joint_vector()
        if q is None or self.arm is None:
            raise ValueError('Arm state is not available')
        tip = self.arm.tip.forward(q)
        camera = self.arm.camera.forward(q)
        return {'q': [float(v) for v in q], 'tip': tip.tolist(), 'camera': camera.tolist()}

    def tool_snapshot(self):
        """The latest wrist image as base64 JPEG, with its sim time."""
        from PIL import Image

        image, stamp = self.image_rgb()
        if image is None:
            raise ValueError('No camera image yet')
        buffer = io.BytesIO()
        Image.fromarray(image).save(buffer, format='JPEG', quality=90)
        return {'jpeg_base64': base64.b64encode(buffer.getvalue()).decode(), 'sim_time_s': stamp}

    def close(self):
        self._finish('cancelled', 'Manager shutdown')
        self.server.shutdown()
        self.server.server_close()
        self.pool.shutdown(wait=False, cancel_futures=True)


def _printable(arguments):
    """Arguments for the task view: no poses as numpy and no huge values."""
    result = {}
    for key, value in arguments.items():
        if isinstance(value, np.ndarray):
            value = value.tolist()
        result[key] = value
    return json.loads(json.dumps(result, default=str))


def main():
    rclpy.init()
    node = Manager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
