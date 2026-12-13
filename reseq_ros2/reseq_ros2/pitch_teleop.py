"""Keyboard teleop for driving the robot and setting the inter-module pitch joints.

Drive commands go to /cmd_vel_teleop (through cmd_vel_mux to the FTL controller),
pitch commands to /inter_module_lift_vel (the FTL manual-lift input), so the FTL
does not overwrite them while driving. As with the remote, one pitch joint at a time:
the FTL sets the other one to 0.
In Gazebo, keys 2/3 switch the pitch joint torque on/off like the S2/S3 switches.
"""
import select
import sys
import termios
import tty
from contextlib import contextmanager

import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

SAMPLE_TIME = 0.08

LINEAR_STEP = 0.02  # [m/s]
ANGULAR_STEP = 0.1  # [rad/s]
PITCH_STEP = 0.05  # [rad] ~2.9 deg
MAX_LINEAR = 0.19  # [m/s] same range as the scaler
MAX_ANGULAR = 1.0  # [rad/s]
MAX_PITCH = 1.2  # [rad] ~69 deg, below the joint limit

# lift types understood by ftl_controller._manual_lift_cb
FRONT_JOINT = 1.0
MIDDLE_JOINT = 2.0

settings = termios.tcgetattr(sys.stdin.fileno())


@contextmanager
def raw_mode(file):
    old_attrs = termios.tcgetattr(file.fileno())
    try:
        tty.setraw(file.fileno())
        yield
    finally:
        termios.tcsetattr(file.fileno(), termios.TCSADRAIN, old_attrs)


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class PitchTeleop(Node):
    def __init__(self):
        super().__init__('pitch_teleop')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.lift_pub = self.create_publisher(Vector3, '/inter_module_lift_vel', 10)
        self.input_timer = self.create_timer(SAMPLE_TIME, self.readLoop)
        self.publish_timer = self.create_timer(SAMPLE_TIME, self.publish_commands)

        self.torque_pubs = [
            self.create_publisher(Bool, f'/sim/pitch_torque/mod{module}', 10) for module in (2, 3)
        ]
        self.measured_pitch = [0.0, 0.0]
        self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 10)

        self.linear = 0.0
        self.angular = 0.0
        self.pitch = [0.0, 0.0]  # [pitch_controller2, pitch_controller3]
        self.torque = [True, True]
        self.active = 0  # pitch joint sent to the FTL
        self.handlers = {
            'w': lambda: self._step_linear(1),
            's': lambda: self._step_linear(-1),
            'a': lambda: self._step_angular(1),
            'd': lambda: self._step_angular(-1),
            'r': lambda: self._step_pitch(0, 1),
            'f': lambda: self._step_pitch(0, -1),
            't': lambda: self._step_pitch(1, 1),
            'g': lambda: self._step_pitch(1, -1),
            '2': lambda: self._toggle_torque(0),
            '3': lambda: self._toggle_torque(1),
            'c': self._stop,
            'v': self._level_pitch,
            'z': self._request_exit,
            '\x03': self._request_exit,  # Ctrl-C
        }
        self.exiting = False
        self.print_legend()

    def print_legend(self):
        print('Publishing to /cmd_vel_teleop and /inter_module_lift_vel')
        print('---------------------------')
        print(f'w/s: forward/backward speed (step {LINEAR_STEP} m/s, max {MAX_LINEAR})')
        print(f'a/d: turn left/right (step {ANGULAR_STEP} rad/s, max {MAX_ANGULAR})')
        print(f'r/f: pitch_controller2 up/down (step {PITCH_STEP} rad), + lifts the head')
        print(f't/g: pitch_controller3 up/down (step {PITCH_STEP} rad), + lifts the tail')
        print('     one pitch joint at a time: moving one sets the other to 0 (FTL)')
        print('2/3: Gazebo only, pitch joint 2/3 torque on/off (S2/S3)')
        print('c: stop (all velocities to 0)')
        print('v: both pitch joints to 0')
        print('z or Ctrl-C to quit')
        print('---------------------------')

    """
        The following function is the adaptation of the one linked below:
        https://github.com/ros2/teleop_twist_keyboard/blob/8a2b696be2461373d6b573eb7a504a9161307b57/teleop_twist_keyboard.py#L105-L114
    """

    def readKey(self):
        with raw_mode(sys.stdin):
            ready, _, _ = select.select([sys.stdin], [], [], 0.1)
            if ready:
                key = sys.stdin.read(1)
            else:
                key = ''
        return key

    def _step_linear(self, direction: int):
        self.linear = round(clamp(self.linear + direction * LINEAR_STEP, MAX_LINEAR), 3)

    def _step_angular(self, direction: int):
        self.angular = round(clamp(self.angular + direction * ANGULAR_STEP, MAX_ANGULAR), 3)

    def _step_pitch(self, joint: int, direction: int):
        self._activate(joint)
        self.pitch[joint] = round(clamp(self.pitch[joint] + direction * PITCH_STEP, MAX_PITCH), 3)

    def _activate(self, joint: int):
        if joint != self.active:
            self.pitch[self.active] = 0.0
            self.active = joint

    def joint_state_cb(self, msg: JointState):
        for name, position in zip(msg.name, msg.position):
            if name == 'mod2__pitch_joint':
                self.measured_pitch[0] = position
            elif name == 'mod3__pitch_joint':
                self.measured_pitch[1] = position

    def _toggle_torque(self, joint: int):
        self.torque[joint] = not self.torque[joint]
        if self.torque[joint]:
            # Hold the current angle
            self._activate(joint)
            self.pitch[joint] = round(clamp(self.measured_pitch[joint], MAX_PITCH), 3)
        self.torque_pubs[joint].publish(Bool(data=self.torque[joint]))

    def _stop(self):
        self.linear = 0.0
        self.angular = 0.0

    def _level_pitch(self):
        self.pitch = [0.0, 0.0]

    def _request_exit(self):
        self._stop()
        self.cmd_pub.publish(Twist())
        self.exiting = True

    def print_status(self):
        # \r\n because the terminal is in raw mode while a key is being read
        torque = ['ON ' if on else 'OFF' for on in self.torque]
        sys.stdout.write(
            f'v={self.linear:+.2f} m/s  w={self.angular:+.2f} rad/s  '
            f'pitch2={self.pitch[0]:+.2f} rad [{torque[0]}]  '
            f'pitch3={self.pitch[1]:+.2f} rad [{torque[1]}]\r\n'
        )
        sys.stdout.flush()

    def handleKey(self, key):
        if key in self.handlers:
            self.handlers[key]()
            if not self.exiting:
                self.print_status()
        return self.exiting

    def publish_commands(self):
        msg = Twist()
        msg.linear.x = self.linear
        msg.angular.z = self.angular
        self.cmd_pub.publish(msg)
        lift_type = (FRONT_JOINT, MIDDLE_JOINT)[self.active]
        self.lift_pub.publish(Vector3(x=self.pitch[self.active], y=0.0, z=lift_type))

    def readLoop(self):
        key = self.readKey()
        if self.handleKey(key):
            self.input_timer.cancel()
            self.publish_timer.cancel()
            self.destroy_node()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def main(args=None):
    rclpy.init(args=args)
    try:
        teleop = PitchTeleop()
    except Exception as err:
        print('Error while starting PitchTeleop node: ' + str(err))
        raise err
    else:
        while rclpy.ok() and not teleop.exiting:
            rclpy.spin_once(teleop)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
