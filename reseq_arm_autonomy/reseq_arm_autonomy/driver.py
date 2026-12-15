"""The step loop of a task: observe, ask the policy, plan, move.

Phases of a policy task:
  observe  wait until the arm is still and a new image arrived, then ask the policy
  ask      wait for the answer (on a worker thread); a bad or late answer stops the task
  move     servo the joints to the planned target
A goto_joints task is only the move phase.
"""

import time

import numpy as np

from .executor import JointServo, MovePlanner, ProgressWatch
from .gate import gate_reason, gated_velocity
from .policies import PolicyError, make_policy
from .ros_interface import RosInterface

# After a task ends we keep sending zero velocity for this long, because the velocity
# controller keeps the last command it was given.
ZERO_AFTER_TASK_S = 1.5
MAX_MODEL_ERRORS_IN_A_ROW = 3


class TaskDriver(RosInterface):
    def __init__(self):
        super().__init__()
        self.planner = None
        self.servo = None
        self.phase = 'idle'
        self.policy = None
        self.guard = None
        self.record = None
        self.q_target = None
        self.progress = None
        self.phase_started = 0.0
        self.last_still_time = 0.0
        self.model_future = None
        self.model_context = None
        self.model_errors = 0
        self.zero_until = 0.0
        self.last_state_time = 0.0
        self.next_beak = 0.0

    # ---- Phase control ----

    def _set_phase(self, phase):
        self.phase = phase
        self.phase_started = self.sim_seconds()

    def _begin_move(self, q_target):
        self.q_target = q_target
        self.progress = ProgressWatch(self.cfg['stuck_timeout_s'])
        self._set_phase('move')

    def _ensure_tools(self):
        if self.arm is not None and self.planner is None:
            self.planner = MovePlanner(self.arm.tip, self.cfg)
            self.servo = JointServo(self.arm.tip, self.cfg)

    def _finish(self, status, reason):
        """End the active task and stop the arm."""
        task = self.tasks.finish(status, reason)
        self._cancel_model()
        if self.policy is not None and hasattr(self.policy, 'close'):
            self.policy.close()
        self.policy = None
        self.guard = None
        self.phase = 'idle'
        self.zero_until = time.monotonic() + ZERO_AFTER_TASK_S
        if rclpy_ok():
            self.publish_velocity(np.zeros(6))
        if task is not None and self.record is not None:
            self.record.event('task_finished', task.view(self.sim_seconds()))
        if self.record is not None:
            self.record.close()
            self.record = None
        return task

    def _cancel_model(self):
        if self.model_future is not None:
            self.model_future.cancel()
        self.model_future = None
        self.model_context = None
        self.model_errors = 0

    # ---- The tick ----

    def _tick(self):
        self._ensure_tools()
        self._handle_requests()
        zero = np.zeros(6)
        velocity = zero
        task = self.tasks.active
        if task is not None:
            self._supervise(task)
        task = self.tasks.active
        if task is not None:
            velocity = self._drive(task)
        self.gate_text = self._gate(task)
        command = gated_velocity(self.gate_text, velocity, zero)
        if task is not None or time.monotonic() < self.zero_until:
            self.publish_velocity(command)
        self._publish_state_twice_a_second()

    def _gate(self, task):
        return gate_reason(
            task is not None, self.received.get('joints'), self.received.get('camera'),
            time.monotonic(), self.cfg, task is not None and task.kind == 'policy',
            self.other_command_publishers(), self.joystick_active())

    def _supervise(self, task):
        if self.tasks.expired():
            self._finish('timed_out', 'task deadline exceeded')
            return
        reason = self._gate(task)
        if reason == 'manual_override':
            self._finish('cancelled', 'manual_override')
        elif reason not in ('open', 'idle'):
            self._finish('failed', reason)

    def _drive(self, task):
        """Return the joint velocity for this tick."""
        q = self.joint_vector()
        if q is None or self.planner is None:
            return np.zeros(6)
        if self.phase == 'move':
            return self._drive_move(task, q)
        if task.kind == 'policy':
            if self.phase == 'observe':
                self._drive_observe(task, q)
            elif self.phase == 'ask':
                self._poll_policy(task, q)
        return np.zeros(6)

    # ---- Move phase ----

    def _drive_move(self, task, q):
        error = float(np.max(np.abs(self.q_target - q)))
        if self.servo.reached(q, self.q_target):
            self._move_done(task)
            return np.zeros(6)
        now = self.sim_seconds()
        if self.progress.update(error, now):
            self._on_stuck(task)
            return np.zeros(6)
        limit = self.cfg['step_timeout_s']
        if task.kind == 'goto_joints':
            limit = self.cfg['goto_timeout_s']
        if now - self.phase_started > limit:
            self._finish('failed', 'step_timeout')
            return np.zeros(6)
        return self.servo.velocity(q, self.q_target)

    def _on_stuck(self, task):
        """The servo stopped getting closer. With the Touch guard on, that is contact."""
        if self.guard is not None and self.guard.is_contact(task.stats.steps):
            self._finish('done', 'contact')
        else:
            self._finish('failed', 'arm_stuck')

    def _move_done(self, task):
        if task.kind == 'goto_joints':
            self._finish('done', 'reached')
            return
        task.stats.add_step()
        self._event_step(task)
        if task.stats.steps >= task.arguments['max_steps']:
            self._finish('max_steps', 'step limit reached')
            return
        self._set_phase('observe')

    # ---- Observe and ask phases ----

    def _drive_observe(self, task, q):
        now = self.sim_seconds()
        if now - self.phase_started < self.cfg['settle_time_s']:
            return
        image, stamp = self.image_rgb()
        if image is None:
            return
        if stamp < self.phase_started + self.cfg['settle_time_s']:
            return
        tip_pose = self.arm.tip.forward(q)
        policy = self.policy
        instruction = task.arguments['instruction']
        self.model_context = {
            'generation': self.tasks.generation, 'started': time.monotonic(),
            'tip_pose': tip_pose, 'q': q, 'image': image,
        }
        self.model_future = self.pool.submit(policy.decide, image, tip_pose, instruction, q)
        task.stats.model_calls += 1
        self._set_phase('ask')

    def _poll_policy(self, task, q):
        future = self.model_future
        context = self.model_context
        waited = time.monotonic() - context['started']
        if not future.done():
            if waited > self.cfg['model_timeout_s']:
                self._finish('failed', 'model_timeout')
            return
        self.model_future = None
        if context['generation'] != self.tasks.generation:
            return
        try:
            move, info = future.result()
        except PolicyError as exc:
            self._model_error(task, str(exc))
            return
        self.model_errors = 0
        task.stats.model_latency_s.append(waited)
        if waited > self.cfg['prediction_max_age_s']:
            self._reject(task, 'answer_too_old', move)
            return
        self._handle_answer(task, q, context, move, info)

    def _model_error(self, task, text):
        self.model_errors += 1
        if self.record is not None:
            self.record.event('model_error', {'error': text})
        if self.model_errors >= MAX_MODEL_ERRORS_IN_A_ROW:
            self._finish('failed', f'model_unavailable: {text[:200]}')
            return
        self._set_phase('observe')

    def _handle_answer(self, task, q, context, move, info):
        self._save_frame(task, context)
        if move.done:
            if self._creep_instead_of_done(task, q, context, move, info):
                return
            self._log_answer(task, context, move, info, 'done')
            self._finish('done', 'policy_done')
            return
        # The arm moved nowhere since the image was taken, so the old q is still valid.
        plan = self.planner.plan(q, move)
        self._log_answer(task, context, move, info, plan.reason or 'ok')
        if plan.clipped:
            task.stats.clipped_moves += 1
        if not plan.ok:
            self._reject(task, plan.reason, move)
            return
        self._begin_move(plan.q_target)

    def _creep_instead_of_done(self, task, q, context, move, info):
        """Touch guard: a model done needs contact first, so creep forward and ask again.

        Returns True when a creep move was started. False means: accept the done (no guard,
        creeps used up, or the creep cannot be planned).
        """
        if self.guard is None:
            return False
        creep = self.guard.creep_move()
        if creep is None:
            return False
        plan = self.planner.plan(q, creep)
        if not plan.ok:
            return False
        self._log_answer(task, context, move, info, 'guard_creep')
        self._begin_move(plan.q_target)
        return True

    def _reject(self, task, reason, move):
        task.stats.add_reject(reason)
        if task.stats.consecutive_rejects >= self.cfg['max_rejected_moves']:
            self._finish('failed', f'too_many_rejected_moves: {reason}')
            return
        self._set_phase('observe')

    # ---- Records ----

    def _save_frame(self, task, context):
        if self.record is None:
            return
        name = f'step_{task.stats.steps:03d}_call_{task.stats.model_calls:03d}'
        self.record.save_image(context['image'], name)
        context['frame'] = name

    def _log_answer(self, task, context, move, info, plan_result):
        if self.record is None:
            return
        self.record.event('answer', {
            'step': task.stats.steps,
            'tip_position': [round(float(v), 4) for v in context['tip_pose'][:3, 3]],
            'frame': context.get('frame'),
            'q': [round(float(v), 5) for v in context['q']],
            'tip_pose': [round(float(v), 5) for v in context['tip_pose'].flatten()],
            'translation_m': [round(float(v), 4) for v in move.translation],
            'rotation_rad': [round(float(v), 4) for v in move.rotation],
            'done': bool(move.done),
            'plan': plan_result,
            'info': info,
        })

    def _event_step(self, task):
        q = self.joint_vector()
        if self.record is None or q is None:
            return
        tip = self.arm.tip.forward(q)
        self.record.event('step_done', {
            'step': task.stats.steps,
            'tip_position': [round(float(v), 4) for v in tip[:3, 3]],
        })

    def _publish_state_twice_a_second(self):
        if time.monotonic() - self.last_state_time < 0.5:
            return
        self.last_state_time = time.monotonic()
        self.publish_status(self.state())

    def state(self):
        task = None
        if self.tasks.active is not None:
            task = self.tasks.active.view(self.sim_seconds())
        q = self.joint_vector()
        tip = None
        if q is not None and self.arm is not None:
            tip = [round(float(v), 4) for v in self.arm.tip.forward(q)[:3, 3]]
        return {
            'gate': self.gate_text,
            'phase': self.phase,
            'ready': self.arm is not None and q is not None,
            'tip_position': tip,
            'ages_s': {'camera': self.age('camera'), 'joints': self.age('joints')},
            'active_task': task,
        }


def rclpy_ok():
    import rclpy

    return rclpy.ok()


def build_policy(arguments, cfg):
    return make_policy(
        arguments['model'], arguments, cfg['model_timeout_s'], cfg['chunk_rows_executed'],
        (cfg['max_step_translation_m'], cfg['max_step_rotation_rad']))
