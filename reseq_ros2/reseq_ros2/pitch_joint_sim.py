import math
import traceback

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from reseq_interfaces.msg import Remote
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray

"""Gazebo-only S2/S3 pitch torque switches.

Reads S2/S3 from /remote (as the scaler does on the robot) and /sim/pitch_torque/modN
(pitch_teleop), and forwards them to the JointTorqueSwitch plugin (reseq_sim). Torque-on
waits briefly for the position command to match the current angle (pitch_teleop holds it).
"""

# Remote.buttons index of the switch of each pitch joint (True = torque on)
SWITCHES = {2: 1, 3: 2}
HOLD_TOLERANCE_RAD = math.radians(1.0)
TORQUE_ON_WAIT_S = 0.3
RESEND_PERIOD_S = 1.0


class PitchJoint:
    def __init__(self):
        self.requested = True  # switch state
        self.forwarded = True  # state sent to the plugin
        self.requested_at = 0.0
        self.command = None  # last position command
        self.position = None  # measured angle


class PitchJointSim(Node):
    def __init__(self):
        super().__init__('pitch_joint_sim')
        num_modules = self.declare_parameter('num_modules', 3).get_parameter_value().integer_value
        self.joints = {m: PitchJoint() for m in range(2, num_modules + 1)}
        self.plugin_pubs = {}
        for m in self.joints:
            self.plugin_pubs[m] = self.create_publisher(
                Bool, f'/model/reseq/joint/mod{m}__pitch_joint/torque_enable', 10
            )
            self.create_subscription(
                Float64MultiArray, f'/pitch_controller{m}/commands',
                lambda msg, m=m: self.command_cb(m, msg), 10,
            )
            self.create_subscription(
                Bool, f'/sim/pitch_torque/mod{m}',
                lambda msg, m=m: self.set_torque(m, msg.data), 10,
            )
        self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 10)
        self.prev_switches = {}
        remote_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1
        )
        self.create_subscription(Remote, '/remote', self.remote_cb, remote_qos)
        self.create_timer(0.02, self.check_pending)
        self.create_timer(RESEND_PERIOD_S, self.resend)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def command_cb(self, m, msg):
        if msg.data:
            self.joints[m].command = msg.data[0]

    def joint_state_cb(self, msg):
        for m, joint in self.joints.items():
            name = f'mod{m}__pitch_joint'
            if name in msg.name:
                joint.position = msg.position[msg.name.index(name)]

    def remote_cb(self, msg):
        for m, button in SWITCHES.items():
            if m in self.joints and len(msg.buttons) > button:
                state = bool(msg.buttons[button])
                if self.prev_switches.get(m) != state:
                    self.prev_switches[m] = state
                    self.set_torque(m, state)

    def set_torque(self, m, enabled):
        joint = self.joints[m]
        if enabled == joint.requested:
            return
        joint.requested = enabled
        joint.requested_at = self.now()
        if not enabled:
            self.forward(m, False)

    def check_pending(self):
        for m, joint in self.joints.items():
            if not joint.requested or joint.forwarded:
                continue
            at_angle = (
                joint.command is not None
                and joint.position is not None
                and abs(joint.command - joint.position) <= HOLD_TOLERANCE_RAD
            )
            if at_angle or self.now() - joint.requested_at > TORQUE_ON_WAIT_S:
                self.forward(m, True)

    def forward(self, m, enabled):
        self.joints[m].forwarded = enabled
        self.plugin_pubs[m].publish(Bool(data=enabled))
        self.get_logger().info(f'Pitch joint {m} torque {"on" if enabled else "off"}')

    def resend(self):
        for m, joint in self.joints.items():
            self.plugin_pubs[m].publish(Bool(data=joint.forwarded))


def main(args=None):
    rclpy.init(args=args)
    try:
        node = PitchJointSim()
        rclpy.spin(node)
    except KeyboardInterrupt:
        rclpy.logging.get_logger('pitch_joint_sim').warn('Pitch joint sim interrupted by user')
    except Exception as err:
        rclpy.logging.get_logger('pitch_joint_sim').fatal(
            f'Error in the pitch joint sim node: {str(err)}\n{traceback.format_exc()}'
        )
    else:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
