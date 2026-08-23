# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Per-robot bridge between the fleet adapter and a namespaced Nav2 stack.

Replaces the REST-based RobotClientAPI of rmf_demos_fleet_adapter with
direct ROS 2 connections:

  * ``/<ns>/navigate_to_pose``   Nav2 NavigateToPose action (commands)
  * ``/<ns>/dock_to_pose``       toio_ros2 NavigateToPose action (docking)
  * ``/<ns>/toio/pose``          PoseStamped in the map frame (position)
  * ``/<ns>/toio/battery_state`` BatteryState (``percentage`` 0.0-1.0 = SoC)

When the pose topic is silent (e.g. Gazebo simulation, where the BLE
node does not run), the position falls back to TF
``map -> <ns>/center``, which both toio_ros2 and toio_gazebo publish.

Because RMF and Nav2 share the same map frame (identity transform),
destination positions from RMF are forwarded to Nav2 unchanged.
"""

import math
import threading
import time

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import rclpy.time
from sensor_msgs.msg import BatteryState
from std_msgs.msg import UInt8
from tf2_ros import TransformException
from toio_msgs.msg import Led

# Nav goal terminal states as reported by get_nav_status()
NAV_STATUS_ACTIVE = 'active'
NAV_STATUS_SUCCEEDED = 'succeeded'
NAV_STATUS_FAILED = 'failed'


class RobotUpdateData:
    """Snapshot of one robot's state for the RMF update loop."""

    def __init__(self, map_name, position, battery_soc):
        self.map = map_name
        self.position = position
        self.battery_soc = battery_soc


class ToioNav2Bridge:
    """Command and state bridge for a single toio cube."""

    # How long a failed probe for the dock action server is remembered. A
    # fleet running without it (simulation) would otherwise pay a blocking
    # wait on the update thread every time it docks.
    DOCK_PROBE_INTERVAL = 30.0  # seconds

    def __init__(
        self,
        node,
        robot_name,
        namespace,
        map_name='L1',
        pose_timeout=5.0,
        tf_buffer=None,
        base_frame=None,
        escape_after_failures=2,
        escape_speed=0.05,
        escape_duration=2.0,
        escape_max_attempts=3,
        escape_bounds=None,
        dock_server_timeout=1.0,
    ):
        self.node = node
        self.robot_name = robot_name
        self.namespace = namespace.strip('/')
        self.map_name = map_name
        self.pose_timeout = pose_timeout
        self.tf_buffer = tf_buffer
        self.base_frame = base_frame or f'{self.namespace}/center'

        self._lock = threading.Lock()
        self._position = None
        self._pose_received_at = None
        # Set once get_data() has returned a position. Distinguishes a robot
        # that is configured but was never on the mat (its pose is simply
        # absent) from one that was seen and then lost (could be anywhere).
        self._ever_reported = False
        # The simulation does not publish a battery level, so assume a
        # full battery until the first message arrives
        self._battery_soc = 1.0

        self._goal_handle = None
        self._nav_cmd_id = None
        self._nav_status = {}
        self._nav_remaining_distance = None

        # Docking (see dock()), tracked separately from the Nav2 goal so one
        # RMF command can run both in sequence under the same cmd_id
        self.dock_server_timeout = dock_server_timeout
        self._dock_goal_handle = None
        self._dock_cmd_id = None
        self._dock_status = {}
        self._dock_server_missing_since = None

        # Escape driving (see _maybe_escape)
        self.escape_after_failures = escape_after_failures
        self.escape_speed = abs(escape_speed)
        self.escape_duration = escape_duration
        self.escape_max_attempts = escape_max_attempts
        self.escape_bounds = escape_bounds
        self._consecutive_failures = 0
        self._escapes_done = 0
        self._escape_timer = None
        self._escape_ends_at = None

        prefix = f'/{self.namespace}' if self.namespace else ''
        self._nav_client = ActionClient(
            node, NavigateToPose, f'{prefix}/navigate_to_pose')
        # Same action type, different server: toio_ros2 exposes the cube's
        # built-in target motion here for the final precise positioning
        self._dock_client = ActionClient(
            node, NavigateToPose, f'{prefix}/dock_to_pose')
        self._pose_sub = node.create_subscription(
            PoseStamped, f'{prefix}/toio/pose', self._pose_cb, 10)
        self._battery_sub = node.create_subscription(
            BatteryState, f'{prefix}/toio/battery_state', self._battery_cb, 10)
        self._cmd_vel_pub = node.create_publisher(
            Twist, f'{prefix}/cmd_vel', 10)
        # Visual / audible feedback while an action holds the robot
        self._led_pub = node.create_publisher(
            Led, f'{prefix}/toio/led_timed', 10)
        self._sound_pub = node.create_publisher(
            UInt8, f'{prefix}/toio/sound', 10)

    # ------------------------------------------------------------------
    # State
    # ------------------------------------------------------------------
    def _pose_cb(self, msg):
        q = msg.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._position = [msg.pose.position.x, msg.pose.position.y, yaw]
            # Use monotonic wall time for staleness: BLE disconnection is a
            # wall-clock concept and must also work while sim time is paused
            self._pose_received_at = time.monotonic()

    def _battery_cb(self, msg):
        # BatteryState.percentage is already normalized to 0.0-1.0
        soc = max(0.0, min(1.0, msg.percentage))
        with self._lock:
            self._battery_soc = soc

    def get_data(self):
        """
        Return the current state, or None while the position is unknown.

        Returning None makes the adapter stop reporting to RMF (e.g. while
        BLE is disconnected and toio_ros2 is reconnecting), so RMF does not
        plan with a stale position.
        """
        with self._lock:
            fresh = (
                self._position is not None
                and self._pose_received_at is not None
                and time.monotonic() - self._pose_received_at
                <= self.pose_timeout)
            if fresh:
                self._ever_reported = True
                return RobotUpdateData(
                    self.map_name, list(self._position), self._battery_soc)
            battery_soc = self._battery_soc

        position = self._position_from_tf()
        if position is None:
            return None
        with self._lock:
            self._ever_reported = True
        return RobotUpdateData(self.map_name, position, battery_soc)

    def has_ever_reported(self):
        """Whether get_data() has returned a position at least once."""
        with self._lock:
            return self._ever_reported

    def _position_from_tf(self):
        """Fall back to TF map -> base_frame (used in simulation)."""
        if self.tf_buffer is None:
            return None
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', self.base_frame, rclpy.time.Time())
        except TransformException:
            return None
        t = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return [t.x, t.y, yaw]

    # ------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------
    def navigate(self, cmd_id, position, speed_limit=None):
        """
        Send a NavigateToPose goal for map coordinates [x, y, yaw].

        Returns False when the action server is unavailable so that the
        caller can retry.
        """
        # An escape drive owns cmd_vel until it finishes. The caller re-issues
        # a failed goal immediately, so cancelling the escape here would abort
        # it after a single cycle and the robot would never actually get out.
        if self.is_escaping():
            return False
        if not self._nav_client.wait_for_server(timeout_sec=1.0):
            return False

        goal = self._make_goal(position)

        with self._lock:
            self._nav_cmd_id = cmd_id
            self._nav_status[cmd_id] = NAV_STATUS_ACTIVE
            self._goal_handle = None
            self._nav_remaining_distance = None

        send_future = self._nav_client.send_goal_async(
            goal,
            feedback_callback=lambda msg: self._feedback_cb(cmd_id, msg))
        send_future.add_done_callback(
            lambda f: self._goal_response_cb(cmd_id, f))
        return True

    def _make_goal(self, position):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(position[0])
        goal.pose.pose.position.y = float(position[1])
        goal.pose.pose.orientation.z = math.sin(position[2] / 2.0)
        goal.pose.pose.orientation.w = math.cos(position[2] / 2.0)
        return goal

    def _feedback_cb(self, cmd_id, msg):
        with self._lock:
            if cmd_id == self._nav_cmd_id:
                self._nav_remaining_distance = \
                    msg.feedback.distance_remaining

    def get_remaining_distance(self):
        """
        Latest Nav2 distance_remaining for the active goal, or None.

        RMF infers task progress from the position reported through
        update(); this value is only exposed for logging and diagnostics.
        """
        with self._lock:
            return self._nav_remaining_distance

    def _goal_response_cb(self, cmd_id, future):
        goal_handle = future.result()
        with self._lock:
            stale = cmd_id != self._nav_cmd_id
        if goal_handle is None or not goal_handle.accepted:
            if not stale:
                self.node.get_logger().error(
                    f'[{self.robot_name}] Nav2 rejected goal '
                    f'(cmd_id {cmd_id})')
                with self._lock:
                    self._nav_status[cmd_id] = NAV_STATUS_FAILED
            return
        if stale:
            # A newer command superseded this goal while it was in flight
            goal_handle.cancel_goal_async()
            return
        with self._lock:
            self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self._result_cb(cmd_id, f))

    def _result_cb(self, cmd_id, future):
        from action_msgs.msg import GoalStatus
        status = future.result().status
        with self._lock:
            if cmd_id != self._nav_cmd_id:
                return
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._nav_status[cmd_id] = NAV_STATUS_SUCCEEDED
                # Moving again means the robot is no longer stuck, so the
                # escape budget is available for the next time it is
                self._consecutive_failures = 0
                self._escapes_done = 0
                failed = False
            elif status == GoalStatus.STATUS_CANCELED:
                # Deliberate cancellation via stop(); leave status active so
                # a stale result never reports completion
                failed = False
            else:
                self._nav_status[cmd_id] = NAV_STATUS_FAILED
                self._consecutive_failures += 1
                failed = True
            self._goal_handle = None
        if failed:
            self._maybe_escape()

    def get_nav_status(self, cmd_id):
        with self._lock:
            return self._nav_status.get(cmd_id, NAV_STATUS_ACTIVE)

    # ------------------------------------------------------------------
    # Docking
    # ------------------------------------------------------------------
    def has_dock_server(self):
        """Report whether the dock action server is up, with a bounded wait."""
        if self._dock_client.server_is_ready():
            with self._lock:
                self._dock_server_missing_since = None
            return True
        with self._lock:
            since = self._dock_server_missing_since
        if since is not None and \
                time.monotonic() - since < self.DOCK_PROBE_INTERVAL:
            return False
        ready = self._dock_client.wait_for_server(
            timeout_sec=self.dock_server_timeout)
        with self._lock:
            self._dock_server_missing_since = \
                None if ready else time.monotonic()
        return ready

    def dock(self, cmd_id, position):
        """
        Send a dock goal for the final precise positioning.

        Always returns True, unlike navigate(): a dock refines a destination
        the robot has already reached, so an unavailable server is reported
        as a failed dock rather than asking the caller to retry - and the
        caller's retry loop would never give up.
        """
        if not self._dock_client.server_is_ready():
            self.node.get_logger().warn(
                f'[{self.robot_name}] dock server went away before the goal '
                f'could be sent (cmd_id {cmd_id})')
            with self._lock:
                self._dock_status[cmd_id] = NAV_STATUS_FAILED
            return True

        with self._lock:
            self._dock_cmd_id = cmd_id
            self._dock_status[cmd_id] = NAV_STATUS_ACTIVE
            self._dock_goal_handle = None

        send_future = self._dock_client.send_goal_async(
            self._make_goal(position))
        send_future.add_done_callback(
            lambda f: self._dock_response_cb(cmd_id, f))
        return True

    def get_dock_status(self, cmd_id):
        with self._lock:
            return self._dock_status.get(cmd_id, NAV_STATUS_ACTIVE)

    def _dock_response_cb(self, cmd_id, future):
        goal_handle = future.result()
        with self._lock:
            stale = cmd_id != self._dock_cmd_id
        if goal_handle is None or not goal_handle.accepted:
            if not stale:
                # The cube is disconnected or already docking; the caller
                # completes on the Nav2 result instead
                self.node.get_logger().warn(
                    f'[{self.robot_name}] dock goal rejected '
                    f'(cmd_id {cmd_id})')
                with self._lock:
                    self._dock_status[cmd_id] = NAV_STATUS_FAILED
            return
        if stale:
            goal_handle.cancel_goal_async()
            return
        with self._lock:
            self._dock_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self._dock_result_cb(cmd_id, f))

    def _dock_result_cb(self, cmd_id, future):
        from action_msgs.msg import GoalStatus
        status = future.result().status
        with self._lock:
            if cmd_id != self._dock_cmd_id:
                return
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._dock_status[cmd_id] = NAV_STATUS_SUCCEEDED
            elif status == GoalStatus.STATUS_CANCELED:
                # Deliberate cancellation via stop(); leave the status active
                # so a stale result never reports completion
                pass
            else:
                self._dock_status[cmd_id] = NAV_STATUS_FAILED
            self._dock_goal_handle = None
        # Deliberately no _maybe_escape() here. The escape drive exists for
        # a robot Nav2 cannot plan out of; a dock fails because the cube lost
        # its Position ID or ran out of time, and reversing off a charger
        # would only make that worse.

    # ------------------------------------------------------------------
    # Escape driving
    # ------------------------------------------------------------------
    def _maybe_escape(self):
        """
        Reverse briefly when Nav2 keeps failing from the current pose.

        A robot that stops inside a peer's costmap footprint cannot be
        rescued by Nav2 itself: the planner refuses to plan out of an
        occupied start ("Failed to create plan with tolerance of ..."), and
        the recovery behaviors refuse to move because their collision check
        rejects the pose they are already standing in ("Collision Ahead -
        Exiting DriveOnHeading"). Clearing the costmap does not help either,
        since the peer is republished on peer_robots_costmap. Without this
        the fleet adapter retries the same goal forever.

        Driving cmd_vel directly is the one thing that gets out, because it
        bypasses the collision checks that are blocking the escape. Reversing
        is safe in the situation that causes this: the robot is nose-to-nose
        with the peer it drove up to, so backwards is away from it.

        Returns True when an escape was started.
        """
        with self._lock:
            if self._escape_timer is not None:
                return False
            if self._consecutive_failures < self.escape_after_failures:
                return False
            if self._escapes_done >= self.escape_max_attempts:
                return False
        # Same source as the state reported to RMF, so this also works off
        # the TF fallback (simulation, where nothing publishes toio/pose)
        data = self.get_data()
        position = data.position if data is not None else None

        # Without a known pose there is no way to tell where reversing would
        # end up, and a cube driven off the play mat loses its Position ID
        # and needs a human to put it back
        if position is None:
            self.node.get_logger().warn(
                f'[{self.robot_name}] not escaping: position unknown')
            return False
        if not self._escape_target_in_bounds(position):
            self.node.get_logger().warn(
                f'[{self.robot_name}] not escaping: reversing would leave '
                f'the mat')
            return False

        with self._lock:
            self._escapes_done += 1
            self._consecutive_failures = 0
            self._escape_ends_at = time.monotonic() + self.escape_duration
            attempt = self._escapes_done
        self.node.get_logger().warn(
            f'[{self.robot_name}] Nav2 cannot plan from the current pose; '
            f'reversing at {self.escape_speed} m/s for {self.escape_duration} '
            f's to escape (attempt {attempt}/{self.escape_max_attempts})')
        # toio_ros2 stops the motors when cmd_vel goes silent for 0.5 s, so
        # the command has to be repeated for the whole escape
        self._escape_timer = self.node.create_timer(0.1, self._escape_tick)
        return True

    def _escape_target_in_bounds(self, position):
        """Check that reversing from `position` stays inside escape_bounds."""
        if self.escape_bounds is None:
            return True
        x_min, y_min, x_max, y_max = self.escape_bounds
        distance = self.escape_speed * self.escape_duration
        x = position[0] - distance * math.cos(position[2])
        y = position[1] - distance * math.sin(position[2])
        return x_min <= x <= x_max and y_min <= y <= y_max

    def _escape_tick(self):
        with self._lock:
            ends_at = self._escape_ends_at
        if ends_at is not None and time.monotonic() < ends_at:
            cmd = Twist()
            cmd.linear.x = -self.escape_speed
            self._cmd_vel_pub.publish(cmd)
            return
        self._cmd_vel_pub.publish(Twist())
        self._cancel_escape()

    def _cancel_escape(self):
        with self._lock:
            timer = self._escape_timer
            self._escape_timer = None
            self._escape_ends_at = None
        if timer is not None:
            timer.cancel()
            self.node.destroy_timer(timer)

    def show_action_feedback(self, color, duration, sound_id):
        """Light the indicator for `duration` and play a chime once."""
        msg = Led()
        msg.color.r, msg.color.g, msg.color.b = [float(c) for c in color]
        msg.color.a = 1.0
        # Let the cube time the light out: sending the duration with the
        # command means no "turn it off" message has to survive the wait
        msg.duration_ms = min(
            int(duration * 1000.0), Led.DURATION_MAX_MS)
        self._led_pub.publish(msg)
        self._sound_pub.publish(UInt8(data=int(sound_id)))

    def is_escaping(self):
        """Report whether an escape drive is in progress."""
        with self._lock:
            return self._escape_timer is not None

    def stop(self, cmd_id):
        """
        Cancel the Nav2 and dock goals for cmd_id.

        toio_ros2 stops the motors on its own when cmd_vel goes silent for
        0.5 s, so cancelling the Nav2 goal is sufficient for a safe stop.
        """
        # An escape drive is our own cmd_vel stream and would keep the robot
        # moving through a stop, so it has to be ended explicitly
        self._cancel_escape()
        with self._lock:
            dock_handle = self._dock_goal_handle \
                if cmd_id == self._dock_cmd_id else None
        if dock_handle is not None:
            # Cancelling the Nav2 goal is not enough during a dock: the
            # target motion runs inside the cube, where cmd_vel going silent
            # does not reach it. Only the dock cancel stops it.
            dock_handle.cancel_goal_async()
        with self._lock:
            if cmd_id != self._nav_cmd_id:
                return True
            goal_handle = self._goal_handle
        if goal_handle is not None:
            goal_handle.cancel_goal_async()
        return True
