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
  * ``/<ns>/toio/pose``          PoseStamped in the map frame (position)
  * ``/<ns>/toio/battery_level`` Float32 battery level (state of charge)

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
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import rclpy.time
from std_msgs.msg import Float32
from tf2_ros import TransformException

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

    def __init__(
        self,
        node,
        robot_name,
        namespace,
        map_name='L1',
        battery_full_level=100.0,
        pose_timeout=5.0,
        tf_buffer=None,
        base_frame=None,
    ):
        self.node = node
        self.robot_name = robot_name
        self.namespace = namespace.strip('/')
        self.map_name = map_name
        self.battery_full_level = battery_full_level
        self.pose_timeout = pose_timeout
        self.tf_buffer = tf_buffer
        self.base_frame = base_frame or f'{self.namespace}/center'

        self._lock = threading.Lock()
        self._position = None
        self._pose_received_at = None
        # The simulation does not publish a battery level, so assume a
        # full battery until the first message arrives
        self._battery_soc = 1.0

        self._goal_handle = None
        self._nav_cmd_id = None
        self._nav_status = {}
        self._nav_remaining_distance = None

        prefix = f'/{self.namespace}' if self.namespace else ''
        self._nav_client = ActionClient(
            node, NavigateToPose, f'{prefix}/navigate_to_pose')
        self._pose_sub = node.create_subscription(
            PoseStamped, f'{prefix}/toio/pose', self._pose_cb, 10)
        self._battery_sub = node.create_subscription(
            Float32, f'{prefix}/toio/battery_level', self._battery_cb, 10)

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
        soc = max(0.0, min(1.0, msg.data / self.battery_full_level))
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
                return RobotUpdateData(
                    self.map_name, list(self._position), self._battery_soc)
            battery_soc = self._battery_soc

        position = self._position_from_tf()
        if position is None:
            return None
        return RobotUpdateData(self.map_name, position, battery_soc)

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
        if not self._nav_client.wait_for_server(timeout_sec=1.0):
            return False

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(position[0])
        goal.pose.pose.position.y = float(position[1])
        goal.pose.pose.orientation.z = math.sin(position[2] / 2.0)
        goal.pose.pose.orientation.w = math.cos(position[2] / 2.0)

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
            elif status == GoalStatus.STATUS_CANCELED:
                # Deliberate cancellation via stop(); leave status active so
                # a stale result never reports completion
                pass
            else:
                self._nav_status[cmd_id] = NAV_STATUS_FAILED
            self._goal_handle = None

    def get_nav_status(self, cmd_id):
        with self._lock:
            return self._nav_status.get(cmd_id, NAV_STATUS_ACTIVE)

    def stop(self, cmd_id):
        """
        Cancel the Nav2 goal for cmd_id.

        toio_ros2 stops the motors on its own when cmd_vel goes silent for
        0.5 s, so cancelling the Nav2 goal is sufficient for a safe stop.
        """
        with self._lock:
            if cmd_id != self._nav_cmd_id:
                return True
            goal_handle = self._goal_handle
        if goal_handle is not None:
            goal_handle.cancel_goal_async()
        return True
