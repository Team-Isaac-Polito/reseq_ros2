import csv
import os
import time as walltime
import traceback
from bisect import bisect_left
from collections import deque
from datetime import datetime
from math import atan2, cos, pi, sin, sqrt

import rclpy
from geometry_msgs.msg import Twist, TwistStamped, Vector3
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import SetBool, Trigger

from reseq_interfaces.msg import Detection
from reseq_interfaces.srv import ComputeCoordinate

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

        # Actual yaw angles from joint_states (for monitoring)
        self.yaw_angles = [0.0] * self.n_mod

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
        self.joint_vel_limit = self.declare_parameter('joint_vel_limit', 3.14).get_parameter_value().double_value

        # Smoothness: per-joint blend between FTL angle and previous joint's command.
        self.smoothness = self.declare_parameter('smoothness', 0.6).get_parameter_value().double_value

        # Track previous sign to detect direction changes and flush the path buffer
        self._prev_sign = 1

        # Time tracking (with wall-clock fallback for sim time startup)
        self.last_time = None
        self.last_wall = None
        self.clock_valid = False  # set True once sim clock returns > 0

        # subscribe to remote (parsed by teleop_twist_joy)
        self.create_subscription(Twist, '/cmd_vel', self.remote_callback, 10)

        self.latest_feedback = None
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 1)

        self.controller_pubs = []
        for i in range(self.n_mod):
            # create publisher for the diff drive controllers
            pub = self.create_publisher(TwistStamped, f'/diff_controller{i + 1}/cmd_vel', 10)
            self.controller_pubs.append(pub)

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

        # Hazmat Safety initialization
        self.distance_threshold = 0.15
        
        # Resolve path to Home directory for log storage
        base_path = os.path.expanduser('~/hazmat_logs')
        
        # timestamp string for unique log file naming
        timestamp_str = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        self.csv_file_path = os.path.join(base_path, f'hazmat_log_{timestamp_str}.csv')
        self.approved_hazmats = []
        self.emergency_stop_active = False
        
        # Create publishers for E-stop and UI alert
        self.estop_pub = self.create_publisher(Bool, '/safety/estop', 10)
        self.ui_alert_pub = self.create_publisher(Bool, '/ui/hazmat_alert', 10)
        
        # Create service for E-stop confirmation
        self.srv_clear_estop = self.create_service(
            Trigger, '/safety/clear_estop', self.handle_clear_estop
        )
        
        # Create client for coordinate computation service
        self.compute_coord_cli = self.create_client(
            ComputeCoordinate, '/detection/compute_coordinate'
        )
        
        # Subscribe to hazmat detection topic
        self.create_subscription(
            Detection, '/object_detection/detections', self.detection_callback, 10
        )
        
        # ROS2 Parameter to enable/disable the emergency stop for hazmats (True by default)
        self.enable_hazmat_estop = (
            self.declare_parameter('enable_hazmat_estop', True).get_parameter_value().bool_value
        )
        
        self.create_timer(0.5, self.publish_ui_heartbeat)
        self.get_logger().info(f'Hazmat Safety initialized. Logs at: {self.csv_file_path}')
    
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
            lift_val = data[0]
            for j in range(self.n_joints):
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
        if lift_type == 1:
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

                # Reconstruct the backward buffer from the current joint commands
                self._bwd_distance = 0.0
                self._bwd_dist.clear()
                self._bwd_heading.clear()
                entries_bwd = []
                cumulative_bwd = self._bwd_head_theta
                for j in range(self.n_joints + 1):
                    entries_bwd.append((-j * self.module_spacing, cumulative_bwd))
                    if j < self.n_joints:
                        cumulative_bwd += self.yaw_commands[self.n_joints - 1 - j]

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

                # Reconstruct the forward path buffer from the current joint commands.
                self._dist.clear()
                self._heading.clear()
                entries = []
                cumulative_h = self.head_theta
                for j in range(self.n_joints + 1):
                    entries.append((self.head_distance - j * self.module_spacing, cumulative_h))
                    if j < self.n_joints:
                        cumulative_h += self.yaw_commands[j]

                # Append in ascending distance order
                for d, h in reversed(entries):
                    self._dist.append(d)
                    self._heading.append(h)
            self._prev_sign = sign

        dt = self._compute_dt()
        if dt <= 0:
            return

        self.update_yaw_angles()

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

            # Compute joint angles: FTL with per-joint cascade blending.
            for j in range(self.n_joints):
                # Compute FTL angle from path buffer
                if is_moving:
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
                    if sign == 1:
                        ftl_angle = -ftl_angle
                    ftl_angle = max(-YAW_LIMIT, min(YAW_LIMIT, ftl_angle))
                else:
                    ftl_angle = (1.0 if angular_vel > 0 else -1.0) * YAW_LIMIT

                # In backward mode, joint j from the last module's perspective maps to
                # physical joint in the yaw_commands array.
                cmd_idx = j if sign == 1 else (self.n_joints - 1 - j)

                # Per-joint blend: front joint = pure FTL, rear joints blend with previous
                if j == 0:
                    target = ftl_angle
                else:
                    # blend_ratio increases with joint index
                    if self.n_joints > 1:
                        blend_ratio = self.smoothness * j / (self.n_joints - 1)
                    else:
                        blend_ratio = 0.0
                    # Previous joint's command (already rate-limited)
                    if sign == 1:
                        prev_cmd = self.yaw_commands[cmd_idx - 1]
                    else:
                        prev_cmd = self.yaw_commands[cmd_idx + 1]
                    target = (1.0 - blend_ratio) * ftl_angle + blend_ratio * prev_cmd

                target = max(-YAW_LIMIT, min(YAW_LIMIT, target))

                # Rate-limit the command change to match physical joint velocity.
                max_delta = self.joint_vel_limit * dt
                delta = target - self.yaw_commands[cmd_idx]
                delta = max(-max_delta, min(max_delta, delta))
                self.yaw_commands[cmd_idx] += delta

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

            if mod_id != modules[-1]:  # for every module except the last one
                if sign == 1:
                    joint_idx = mod_id
                else:
                    # Backward: modules iterate [n-1, n-2, ..., 0].
                    joint_idx = mod_id - 1

                if 0 <= joint_idx < self.n_joints:
                    # Kinematic model uses heading change (positive = left turn)
                    # yaw_commands stores URDF angle (negative = left turn)
                    yaw_angle = -sign * self.yaw_commands[joint_idx]
                else:
                    yaw_angle = 0.0

                linear_vel, angular_vel = self.kinematic(
                    linear_vel, angular_vel, yaw_angle, reverse=reverse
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

    def kinematic(self, linear_vel, angular_vel, yaw_angle, reverse=False):
        """Compute the next module velocity in the selected traversal direction."""
        if reverse:
            return (
                linear_vel * cos(yaw_angle)
                + self.b * angular_vel * sin(yaw_angle),
                (
                    linear_vel * sin(yaw_angle)
                    - self.b * angular_vel * cos(yaw_angle)
                )
                / self.a,
            )

        linear_out = linear_vel * cos(yaw_angle) + self.a * angular_vel * sin(yaw_angle)
        angular_out = (
            linear_vel * sin(yaw_angle) - self.a * angular_vel * cos(yaw_angle)
        ) / self.b

        return linear_out, angular_out

    # update the latest joint states
    def joint_state_callback(self, msg):
        self.latest_feedback = msg

    # update yaw angles from the latest joint states
    def update_yaw_angles(self):
        if self.latest_feedback is None:
            return
        for i in range(self.n_mod):
            joint_name = f'mod{i + 1}__yaw_joint'
            if joint_name in self.latest_feedback.name:
                idx = self.latest_feedback.name.index(joint_name)
                self.yaw_angles[i] = self.latest_feedback.position[idx]

    def publish_ui_heartbeat(self):
        """Periodically broadcasts the safety state to keep the mobile application UI synchronized."""
        alert_msg = Bool()
        alert_msg.data = self.emergency_stop_active
        self.ui_alert_pub.publish(alert_msg)

    def save_hazmat_to_csv(self, name, x, y, z):
        """Appends the newly approved hazmat coordinates to RAM list and permanent unique CSV file."""
        self.approved_hazmats.append((x, y, z))
        os.makedirs(os.path.dirname(self.csv_file_path), exist_ok=True)
        write_header = not os.path.exists(self.csv_file_path) or os.path.getsize(self.csv_file_path) == 0

        with open(self.csv_file_path, mode='a', newline='') as file:
            writer = csv.writer(file)
            if write_header:
                writer.writerow(['timestamp', 'name', 'x', 'y', 'z'])
            writer.writerow([datetime.now().isoformat(), name, x, y, z])

    def detection_callback(self, msg):
        """Processes incoming object detections."""
        if msg.type == 'hazmat':
            if not self.compute_coord_cli.wait_for_service(timeout_sec=0.5):
                self.get_logger().warn('Coordinate service unavailable, skipping hazmat check.')
                return

            req = ComputeCoordinate.Request()
            req.detection = msg
            future = self.compute_coord_cli.call_async(req)
            future.add_done_callback(
                lambda f, hazmat_name=msg.name: self.handle_compute_response(f, hazmat_name)
            )

    def handle_compute_response(self, future, name=''):
        """Apply emergency brake if returned 3D coordinates are new"""
        try:
            response = future.result()

            if response.success and response.point:
                x = response.point.point.x
                y = response.point.point.y
                z = response.point.point.z

                is_new = True
                for saved_x, saved_y, saved_z in self.approved_hazmats:
                    distance = sqrt((x - saved_x) ** 2 + (y - saved_y) ** 2 + (z - saved_z) ** 2)
                    if distance < self.distance_threshold:
                        is_new = False
                        break

                if is_new:
                    if self.enable_hazmat_estop:
                        self.get_logger().info(
                            f'NEW HAZMAT DETECTED [X:{x:.2f}, Y:{y:.2f}]! Triggering emergency stop.'
                        )

                        self.emergency_stop_active = True
                        self.publish_ui_heartbeat()

                        stop_msg = Bool()
                        stop_msg.data = True
                        self.estop_pub.publish(stop_msg)

                        for pub in self.controller_pubs:
                            pub.publish(TwistStamped())

                        self.save_hazmat_to_csv(name, x, y, z)
                        self.get_logger().info(
                            'Coordinates cached. Awaiting UI operator validation...'
                        )
                    else:
                        self.get_logger().info(
                            f'NEW HAZMAT DETECTED [X:{x:.2f}, Y:{y:.2f}] but E-STOP is disabled via parameter.'
                        )
                        self.save_hazmat_to_csv(name, x, y, z)

        except Exception as e:
            self.get_logger().error(f'Error computing 3D coordinate for hazmat: {e}')

    def handle_clear_estop(self, request, response):
        """It starts when the UI operator clicks 'Continue', allowing the robot to resume operation."""
        self.emergency_stop_active = False
        self.publish_ui_heartbeat()

        release_msg = Bool()
        release_msg.data = False
        self.estop_pub.publish(release_msg)

        response.success = True
        response.message = 'Emergency stop released successfully. Robot ready to resume.'
        return response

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
