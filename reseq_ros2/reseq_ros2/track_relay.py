import traceback

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

"""Gazebo-only bridge between ros2_control and the simulated tracks.

diff_drive_controller drives the rear wheel joints exactly like on the real robot. In the
track simulation those wheels touch nothing: this node reads their speed from /joint_states
and sends the matching surface speed (omega * r_eq) to the TrackController of each track.
"""

SIDES = ('left', 'right')


class TrackRelay(Node):
    def __init__(self):
        super().__init__('track_relay')

        num_modules = self.declare_parameter('num_modules', 3).get_parameter_value().integer_value
        self.wheel_radius = (
            self.declare_parameter('wheel_radius', 0.0609).get_parameter_value().double_value
        )
        model_name = (
            self.declare_parameter('model_name', 'reseq').get_parameter_value().string_value
        )

        # wheel joint name -> publisher of the track on the same side of the same module
        self.track_pubs = {}
        for module in range(1, num_modules + 1):
            for side in SIDES:
                topic = f'/model/{model_name}/link/{side}_track_{module}_link/track_cmd_vel'
                self.track_pubs[f'mod{module}__{side}_back_wheel'] = self.create_publisher(
                    Float64, topic, 10
                )

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)

    def joint_state_callback(self, msg: JointState):
        if not msg.velocity:
            return
        for name, velocity in zip(msg.name, msg.velocity):
            pub = self.track_pubs.get(name)
            if pub is not None:
                pub.publish(Float64(data=velocity * self.wheel_radius))


def main(args=None):
    rclpy.init(args=args)
    try:
        relay = TrackRelay()
        rclpy.spin(relay)
    except KeyboardInterrupt:
        rclpy.logging.get_logger('track_relay').warn('Track relay node interrupted by user')
    except Exception as err:
        rclpy.logging.get_logger('track_relay').fatal(
            f'Error in the Track relay node: {str(err)}\n{traceback.format_exc()}'
        )
    else:
        relay.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
