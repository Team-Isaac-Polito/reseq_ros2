#!/usr/bin/env python3
"""Accumulate the robot's traveled trajectory in the map frame and publish nav_msgs/Path."""

import math

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class TrajectoryPublisher(Node):
    """Sample map -> base_link via TF2 and publish the traveled Path on /trajectory."""

    def __init__(self):
        super().__init__('trajectory_publisher')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('trajectory_topic', '/trajectory')
        self.declare_parameter('sample_rate_hz', 5.0)
        self.declare_parameter('min_distance_m', 0.05)
        self.declare_parameter('min_yaw_rad', 0.15)

        self.map_frame = self.get_parameter('map_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.trajectory_topic = (
            self.get_parameter('trajectory_topic').get_parameter_value().string_value
        )
        sample_rate_hz = self.get_parameter('sample_rate_hz').get_parameter_value().double_value
        self.min_distance_m = (
            self.get_parameter('min_distance_m').get_parameter_value().double_value
        )
        self.min_yaw_rad = self.get_parameter('min_yaw_rad').get_parameter_value().double_value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.path_pub = self.create_publisher(Path, self.trajectory_topic, qos)

        self._poses: list[PoseStamped] = []
        self._last_xy: tuple[float, float] | None = None
        self._last_yaw: float | None = None

        period = 1.0 / max(sample_rate_hz, 0.5)
        self.timer = self.create_timer(period, self._on_timer)

    @staticmethod
    def _yaw_from_quat(q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _angle_diff(a: float, b: float) -> float:
        diff = (a - b + math.pi) % (2.0 * math.pi) - math.pi
        return abs(diff)

    def _on_timer(self) -> None:
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.05),
            )
        except tf2_ros.TransformException:
            return

        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = self._yaw_from_quat(q)

        if self._last_xy is not None and self._last_yaw is not None:
            dist = math.hypot(t.x - self._last_xy[0], t.y - self._last_xy[1])
            dyaw = self._angle_diff(yaw, self._last_yaw)
            if dist < self.min_distance_m and dyaw < self.min_yaw_rad:
                return

        pose = PoseStamped()
        pose.header.stamp = tf.header.stamp
        pose.header.frame_id = self.map_frame
        pose.pose.position.x = t.x
        pose.pose.position.y = t.y
        pose.pose.position.z = t.z
        pose.pose.orientation = q

        self._poses.append(pose)
        self._last_xy = (t.x, t.y)
        self._last_yaw = yaw

        path_msg = Path()
        path_msg.header.stamp = tf.header.stamp
        path_msg.header.frame_id = self.map_frame
        path_msg.poses = list(self._poses)
        self.path_pub.publish(path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
