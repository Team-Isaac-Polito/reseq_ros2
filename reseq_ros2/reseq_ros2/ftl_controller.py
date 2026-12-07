import time as walltime
import traceback
from bisect import bisect_left
from collections import deque
from math import atan2, cos, isfinite, pi, sin

import rclpy
from geometry_msgs.msg import Twist, TwistStamped, Vector3
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool

"""ROS node with follow-the-leader control for a snake-like modular robot.

Each rear module follows the exact path the head traced, with a spatial
delay of one module_spacing per joint. The head's heading is tracked via
dead-reckoning from cmd_vel, and stored in a distance-indexed path buffer.

Joint angle computation (follow-the-leader):
    For joint j between module j and module j+1:
        front_heading = heading at (head_distance - j * module_spacing)
        rear_heading  = heading at (head_distance - (j+1) * module_spacing)
        joint_angle   = rear_heading - front_heading

    This directly gives the URDF joint value: negative for left turns
    (rear module hasn't turned as much yet → points right relative to front).

The kinematic model computes per-module velocities using the
joint angles to account for the geometric coupling between modules.
"""

# Joint limits from URDF
YAW_LIMIT = pi / 4
PITCH_LIMIT = pi / 2


class FtlController(Node):
    def __init__(self):
        super().__init__('ftl_controller')

        # Declaring parameters and getting values
        self.a = self.declare_parameter('a', 0.0).get_parameter_value().double_value
        self.b = self.declare_parameter('b', 0.0).get_parameter_value().double_value
        self.modules = (
            self.declare_parameter('modules', [0]).get_parameter_value().integer_array_value
        )

        # create the enable/disable service
        self.enabled = True
        self.create_service(SetBool, '/ftl_controller/enable', self.handle_enable)

        self.n_mod = len(self.modules)
        self.n_joints = self.n_mod - 1
        self.module_spacing = self.a + self.b
        self.passive_yaw = self.declare_parameter('passive_yaw', False).value

        # Module 1 has no incoming yaw joint; module N's yaw is index N-1.
        self.yaw_angles = [0.0] * self.n_mod
        self.yaw_feedback_at = [None] * self.n_mod
        self.last_feedback_warning = 0.0

        # Follow-the-leader path tracking
        # Head heading tracked via dead-reckoning from cmd_vel
        self.head_theta = 0.0  # accumulated heading (radians)
        self.head_distance = 0.0  # cumulative distance traveled

        # Path buffer: parallel lists for O(1) append + O(log n) binary search
        # _dist[i] is monotonically increasing, _heading[i] is the head heading at that distance
        self._dist = deque(maxlen=5000)
        self._heading = deque(maxlen=5000)
        self._dist.append(0.0)
        self._heading.append(0.0)

        # Backward path buffer — rebuilt fresh on each forward→backward switch.
        self._bwd_dist = deque(maxlen=5000)
        self._bwd_heading = deque(maxlen=5000)
        self._bwd_distance = 0.0
        self._bwd_head_theta = 0.0
        self._bwd_dist.append(0.0)
        self._bwd_heading.append(0.0)

        # Commanded yaw angles per joint (stores URDF joint angles)
        self.yaw_commands = [0.0] * self.n_joints
        self.yaw_targets = [0.0] * self.n_joints
        self.joint_vel_limit = self.declare_parameter('joint_vel_limit', 3.14).get_parameter_value().double_value
        self.smoothness = self.declare_parameter('smoothness', 0.6).get_parameter_value().double_value

        # Track previous sign to detect direction changes and flush the path buffer
        self._prev_sign = 1

        # Time tracking (with wall-clock fallback for sim time startup)
        self.last_time = None
        self.last_wall = None
        self.clock_valid = False  # set True once sim clock returns > 0

        # subscribe to remote (parsed by teleop_twist_joy)
        self.create_subscription(Twist, '/cmd_vel', self.remote_callback, 10)

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 1)

        self.controller_pubs = []
        for i in range(self.n_mod):
            # create publisher for the diff drive controllers
            pub = self.create_publisher(TwistStamped, f'/diff_controller{i + 1}/cmd_vel', 10)
            self.controller_pubs.append(pub)
        # Sim only: module 1 caster wheels get the same command as diff_controller1
        self.caster_pub = self.create_publisher(TwistStamped, '/caster_controller/cmd_vel', 10)

        # create publishers for yaw joint controllers (ForwardCommandController)
        self.yaw_pubs = []
        for i in range(self.n_joints):
            pub = self.create_publisher(Float64MultiArray, f'/yaw_controller{i + 2}/commands', 10)
            self.yaw_pubs.append(pub)

        # create publishers for pitch joint controllers (ForwardCommandController)
        self.pitch_pubs = []
        for i in range(self.n_joints):
            pub = self.create_publisher(
                Float64MultiArray, f'/pitch_controller{i + 2}/commands', 10
            )
            self.pitch_pubs.append(pub)

        # Joint lift integration: subscribe to lift commands from TOF-based obstacle detector
        self._lift_commands = [0.0] * self.n_joints
        self._manual_lift_commands = [0.0] * self.n_joints
        self.create_subscription(
            Float64MultiArray,
            '/joint_lift/commands',
            self._lift_cb,
            10,
        )
        self.create_subscription(
            Vector3,
            '/inter_module_lift_vel',
            self._manual_lift_cb,
            10,
        )

    def _publish_pitch_commands(self):
        for cmd_idx in range(self.n_joints):
            pitch_cmd = self._lift_commands[cmd_idx] + self._manual_lift_commands[cmd_idx]
            pitch_cmd = max(-PITCH_LIMIT, min(PITCH_LIMIT, pitch_cmd))

            pitch_msg = Float64MultiArray()
            pitch_msg.data = [pitch_cmd]
            self.pitch_pubs[cmd_idx].publish(pitch_msg)

    def _lift_cb(self, msg: Float64MultiArray):
        """Receive joint lift commands from the TOF-based obstacle detector."""
        data = msg.data
        if len(data) >= 1:
            # Distribute lift across joints: front joints get more lift
            lift_val = data[0]
            for j in range(self.n_joints):
                # Front joint (j=0) gets full lift, rear joints get progressively less
                if self.n_joints > 1:
                    factor = 1.0 - (j / (self.n_joints - 1)) * 0.5
                else:
                    factor = 1.0
                self._lift_commands[j] = lift_val * factor

        self._publish_pitch_commands()

    def _manual_lift_cb(self, msg: Vector3):
        """Receive manual lift commands from the teleop scaler."""
        lift_type = int(round(msg.z))
        self._manual_lift_commands = [0.0] * self.n_joints

        if lift_type == 1:  # Front joint lift
            if self.n_joints > 0:
                self._manual_lift_commands[0] = max(-PITCH_LIMIT, min(PITCH_LIMIT, msg.x))
            else:
                self.get_logger().warning('No joints available for front lift')

        if lift_type == 2:
            if self.n_joints > 1:
                self._manual_lift_commands[1] = max(-PITCH_LIMIT, min(PITCH_LIMIT, msg.x))
            else:
                self.get_logger().warning('No joints available for middle lift')

        self._publish_pitch_commands()

    def handle_enable(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        self.enabled = request.data

        if not self.enabled:
            for pub in self.controller_pubs:
                pub.publish(TwistStamped())  # stop all drive controllers

        response.success = True
        response.message = 'FTL Controller enabled' if self.enabled else 'FTL Controller disabled'
        self.get_logger().info(response.message)
        return response

    def _compute_dt(self):
        """Compute time step, using wall clock as fallback when sim clock is stuck at 0."""
        now = self.get_clock().now()
        wall_now = walltime.monotonic()

        if self.last_time is None:
            self.last_time = now
            self.last_wall = wall_now
            return 0.0

        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        # Detect sim clock stuck at 0
        if dt <= 0 or (not self.clock_valid and now.nanoseconds == 0):
            # Use wall clock as fallback
            dt = wall_now - self.last_wall

        if now.nanoseconds > 0:
            self.clock_valid = True

        self.last_wall = wall_now

        # Safety cap: discard unreasonably large gaps (e.g. sim clock jumps)
        return min(dt, 0.5)

    def remote_callback(self, msg: Twist):
        if not self.enabled:
            self.get_logger().debug('FTL controller node is disabled, ignoring command')
            return

        if self.passive_yaw:
            now = walltime.monotonic()
            if any(
                stamp is None or now - stamp > 0.5
                for stamp in self.yaw_feedback_at[1:]
            ):
                # Never propagate with assumed joint angles on a passive robot.
                for pub in self.controller_pubs:
                    pub.publish(TwistStamped())
                if now - self.last_feedback_warning > 2.0:
                    self.get_logger().warning(
                        'Passive yaw feedback missing or stale; stopping traction'
                    )
                    self.last_feedback_warning = now
                return

        # extract information from ROS Twist message
        linear_vel = msg.linear.x
        angular_vel = msg.angular.z
        sign = 1 if linear_vel >= 0 else -1

        # On direction reversal, reset the appropriate path buffer.
        if sign != self._prev_sign:
            if sign == -1:  # forward → backward: last module becomes physical head
                # Compute the last module's current heading from the forward path buffer.
                last_lag_dist = self.head_distance - self.n_joints * self.module_spacing
                self._bwd_head_theta = self._interp_heading(last_lag_dist)

                # Reconstruct the backward buffer from the current joint angles
                self._bwd_distance = 0.0
                self._bwd_dist.clear()
                self._bwd_heading.clear()
                entries_bwd = []
                cumulative_bwd = self._bwd_head_theta
                for j in range(self.n_joints + 1):
                    entries_bwd.append((-j * self.module_spacing, cumulative_bwd))
                    if j < self.n_joints:
                        cumulative_bwd += self._joint_yaw(self.n_joints - 1 - j)

                # Append in ascending distance order
                for d, h in reversed(entries_bwd):
                    self._bwd_dist.append(d)
                    self._bwd_heading.append(h)

            else:
                # Update head_theta to the first module's actual current heading.
                first_lag_dist = self._bwd_distance - self.n_joints * self.module_spacing
                if first_lag_dist >= 0.0:
                    self.head_theta = self._interp_heading(
                        first_lag_dist, self._bwd_dist, self._bwd_heading
                    )

                # Reconstruct the forward path buffer from the current joint angles.
                self._dist.clear()
                self._heading.clear()
                entries = []
                cumulative_h = self.head_theta
                for j in range(self.n_joints + 1):
                    entries.append((self.head_distance - j * self.module_spacing, cumulative_h))
                    if j < self.n_joints:
                        cumulative_h -= self._joint_yaw(j)

                # Append in ascending distance order
                for d, h in reversed(entries):
                    self._dist.append(d)
                    self._heading.append(h)
            # Keep target filtering continuous across a direction change.
            self.yaw_targets = self.yaw_commands.copy()
            self._prev_sign = sign

        dt = self._compute_dt()
        if dt <= 0:
            return

        abs_v = abs(linear_vel)
        abs_w = abs(angular_vel)

        is_rotating = abs_w > 0.05
        is_moving = abs_v > 0.01

        if is_rotating or is_moving:
            if sign == 1:
                # Forward: dead-reckon first module heading from cmd_vel.
                self.head_theta += angular_vel * dt
                if is_moving:
                    self.head_distance += abs_v * dt
                else:
                    # Pure rotation: virtual advance so the buffer fills.
                    virtual_v = abs_w * self.module_spacing * 2.0
                    self.head_distance += virtual_v * dt

                self._dist.append(self.head_distance)
                self._heading.append(self.head_theta)
                max_lookback = (self.n_joints + 1) * self.module_spacing + 0.5
                min_needed = self.head_distance - max_lookback
                while len(self._dist) > 2 and self._dist[1] < min_needed:
                    self._dist.popleft()
                    self._heading.popleft()
            else:
                # Backward: dead-reckon last module (new head) heading into its own buffer.
                self._bwd_head_theta += angular_vel * dt
                if is_moving:
                    self._bwd_distance += abs_v * dt
                else:
                    # Pure rotation: virtual advance so the buffer fills.
                    virtual_v = abs_w * self.module_spacing * 2.0
                    self._bwd_distance += virtual_v * dt

                self._bwd_dist.append(self._bwd_distance)
                self._bwd_heading.append(self._bwd_head_theta)
                max_lookback = (self.n_joints + 1) * self.module_spacing + 0.5
                min_needed = self._bwd_distance - max_lookback
                while len(self._bwd_dist) > 2 and self._bwd_dist[1] < min_needed:
                    self._bwd_dist.popleft()
                    self._bwd_heading.popleft()

            # Compute the spatial FTL angles first. Smoothing must operate on
            # this snapshot, not on actuator commands.
            ftl_angles = []
            for j in range(self.n_joints):
                # Compute FTL angle from path buffer
                if is_moving or is_rotating:
                    if sign == 1:
                        # Forward: followers lag behind (lower accumulated distance).
                        front_dist = self.head_distance - j * self.module_spacing
                        rear_dist = self.head_distance - (j + 1) * self.module_spacing
                        front_heading = self._interp_heading(front_dist)
                        rear_heading = self._interp_heading(rear_dist)
                    else:
                        # Backward: followers lag behind the last module in backward-distance.
                        front_dist = self._bwd_distance - j * self.module_spacing
                        rear_dist = self._bwd_distance - (j + 1) * self.module_spacing
                        front_heading = self._interp_heading(
                            front_dist, self._bwd_dist, self._bwd_heading
                        )
                        rear_heading = self._interp_heading(
                            rear_dist, self._bwd_dist, self._bwd_heading
                        )
                    ftl_angle = atan2(sin(rear_heading - front_heading), cos(rear_heading - front_heading))
                    if sign == -1:
                        ftl_angle = -ftl_angle
                    ftl_angle = max(-YAW_LIMIT, min(YAW_LIMIT, ftl_angle))

                ftl_angles.append(ftl_angle)

            # Apply a one-joint spatial preview to the FTL snapshot.
            for j, ftl_angle in enumerate(ftl_angles):
                cmd_idx = j if sign == 1 else (self.n_joints - 1 - j)
                if j == 0 or not is_moving:
                    target = ftl_angle
                else:
                    blend_ratio = self.smoothness
                    if abs(ftl_angle) < 1e-6:
                        target = 0.0
                    else:
                        previous_ftl_angle = ftl_angles[j - 1]
                        target = (
                            (1.0 - blend_ratio) * ftl_angle
                            + blend_ratio * previous_ftl_angle
                        )

                target = max(-YAW_LIMIT, min(YAW_LIMIT, target))

                # Limit target motion by distance travelled.
                if self.module_spacing > 0.0:
                    path_step = abs_v * dt
                    if not is_moving and is_rotating:
                        path_step = abs_w * self.module_spacing * 2.0 * dt
                    target_alpha = min(1.0, path_step / self.module_spacing)
                else:
                    target_alpha = 1.0
                self.yaw_targets[cmd_idx] += target_alpha * (
                    target - self.yaw_targets[cmd_idx]
                )

                # Rate-limit the command change to match physical joint velocity.
                max_delta = self.joint_vel_limit * dt
                delta = self.yaw_targets[cmd_idx] - self.yaw_commands[cmd_idx]
                delta = max(-max_delta, min(max_delta, delta))
                self.yaw_commands[cmd_idx] += delta

                if not self.passive_yaw:
                    yaw_msg = Float64MultiArray()
                    yaw_msg.data = [self.yaw_commands[cmd_idx]]
                    self.yaw_pubs[cmd_idx].publish(yaw_msg)

        # Keep pitch command publishing available during drive updates too.
        self._publish_pitch_commands()

        # Compute per-module velocities using the FTL kinematic model.
        modules = list(range(self.n_mod))
        reverse = sign == -1
        if reverse:
            modules.reverse()

        for mod_id in modules:
            out_msg = TwistStamped()
            out_msg.header.stamp = self.get_clock().now().to_msg()
            out_msg.twist.linear.x = linear_vel
            out_msg.twist.angular.z = angular_vel

            if self.enabled:
                self.controller_pubs[mod_id].publish(out_msg)
                if mod_id == 0:
                    self.caster_pub.publish(out_msg)

            if mod_id != modules[-1]:  # for every module except the last one
                if sign == 1:
                    joint_idx = mod_id
                else:
                    # Backward: modules iterate [n-1, n-2, ..., 0].
                    joint_idx = mod_id - 1

                if 0 <= joint_idx < self.n_joints:
                    # URDF yaw = rear module heading relative to front module,
                    # regardless of the direction of travel.
                    joint_yaw = self._joint_yaw(joint_idx)
                else:
                    joint_yaw = 0.0

                linear_vel, angular_vel = self.kinematic(
                    linear_vel, angular_vel, joint_yaw, reverse=reverse
                )

                self.get_logger().debug(f'Output lin:{linear_vel}, ang:{angular_vel}, sign:{sign}')

    def _interp_heading(self, target_dist, dist_buf=None, heading_buf=None):
        """Interpolate heading from a path buffer using binary search.

        Uses the forward buffer (_dist/_heading) by default; pass _bwd_dist/_bwd_heading
        for the backward buffer.
        """
        if dist_buf is None:
            dist_buf = self._dist
        if heading_buf is None:
            heading_buf = self._heading

        if not dist_buf:
            return 0.0

        if target_dist <= dist_buf[0]:
            return heading_buf[0]
        if target_dist >= dist_buf[-1]:
            return heading_buf[-1]

        # Binary search for the interval containing target_dist
        idx = bisect_left(dist_buf, target_dist)

        if idx == 0:
            return heading_buf[0]
        if idx >= len(dist_buf):
            return heading_buf[-1]

        d0 = dist_buf[idx - 1]
        d1 = dist_buf[idx]
        if d1 == d0:
            return heading_buf[idx - 1]

        t = (target_dist - d0) / (d1 - d0)
        h0 = heading_buf[idx - 1]
        h1 = heading_buf[idx]
        return h0 + t * (h1 - h0)

    def kinematic(self, linear_vel, angular_vel, joint_yaw, reverse=False):
        """Propagate a module's twist through the shared yaw hinge.

        The URDF yaw is the rear module's orientation relative to the front.
        For forward motion the source uses its rear hinge (b) and the follower
        its front hinge (a); for reverse motion these distances swap roles.
        The hinge-point velocity must agree in both module frames.
        """
        source_arm = self.a if reverse else self.b
        follower_arm = self.b if reverse else self.a
        yaw_angle = -joint_yaw  # Transform from source to follower frame.

        linear_out = (
            linear_vel * cos(yaw_angle)
            + source_arm * angular_vel * sin(yaw_angle)
        )
        angular_out = (
            linear_vel * sin(yaw_angle)
            - source_arm * angular_vel * cos(yaw_angle)
        ) / follower_arm
        return linear_out, angular_out

    def _joint_yaw(self, joint_idx):
        """Use measured yaw for passive joints; preserve active-yaw behavior."""
        if self.passive_yaw:
            return self.yaw_angles[joint_idx + 1]
        return self.yaw_commands[joint_idx]

    def joint_state_callback(self, msg):
        now = walltime.monotonic()
        for i in range(1, self.n_mod):
            joint_name = f'mod{i + 1}__yaw_joint'
            if joint_name not in msg.name:
                continue
            idx = msg.name.index(joint_name)
            if idx >= len(msg.position):
                continue
            angle = msg.position[idx]
            # Firmware's failed AS5048B read reports -1000 degrees; reject it.
            if isfinite(angle) and abs(angle) <= YAW_LIMIT + 0.1:
                self.yaw_angles[i] = angle
                self.yaw_feedback_at[i] = now
            else:
                self.yaw_feedback_at[i] = None


def main(args=None):
    rclpy.init(args=args)
    try:
        controller = FtlController()
        rclpy.spin(controller)
    except KeyboardInterrupt:
        rclpy.logging.get_logger('ftl_controller').warn('FTL Controller node interrupted by user')
    except Exception as err:
        rclpy.logging.get_logger('ftl_controller').fatal(
            f'Error in the FTL Controller node: {str(err)}\n{traceback.format_exc()}'
        )
    else:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
