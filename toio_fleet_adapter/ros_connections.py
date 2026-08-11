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
Fleet-wide ROS interfaces that are not part of the EasyFullControl callbacks.

Lane closure and speed limits let an operator take part of the nav graph out
of service at runtime, which is also how a lane conflict is forced for
testing: close one corridor and the robots have to negotiate over the other.

Modelled on rmf_demos_fleet_adapter's ros_connections().
"""

from rclpy.qos import qos_profile_system_default
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy as Reliability

from rmf_adapter.fleet_update_handle import SpeedLimitRequest as HandleSpeedLimit

from rmf_fleet_msgs.msg import ClosedLanes
from rmf_fleet_msgs.msg import LaneRequest
from rmf_fleet_msgs.msg import ModeRequest
from rmf_fleet_msgs.msg import RobotMode
from rmf_fleet_msgs.msg import SpeedLimitRequest


class FleetRosInterfaces:
    """Subscriptions and publishers shared by the whole fleet."""

    def __init__(self, node, fleet_handle, robots):
        self.node = node
        self.fleet_handle = fleet_handle
        self.robots = robots
        self.fleet_name = fleet_handle.more().fleet_name
        self.closed_lanes = set()
        self.speed_limited_lanes = {}

        # An operator's console subscribes after the request was served, so
        # the current set of closed lanes has to be latched
        transient_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=1,
            reliability=Reliability.RELIABLE,
            durability=Durability.TRANSIENT_LOCAL,
        )
        self.closed_lanes_pub = node.create_publisher(
            ClosedLanes, 'closed_lanes', qos_profile=transient_qos)

        self.subscriptions = [
            node.create_subscription(
                LaneRequest, 'lane_closure_requests',
                self.lane_request_cb,
                qos_profile=qos_profile_system_default),
            node.create_subscription(
                SpeedLimitRequest, 'speed_limit_requests',
                self.speed_limit_request_cb,
                qos_profile=qos_profile_system_default),
            node.create_subscription(
                ModeRequest, 'action_execution_notice',
                self.mode_request_cb,
                qos_profile=qos_profile_system_default),
        ]

        self.publish_closed_lanes()

    def _for_this_fleet(self, msg):
        if msg.fleet_name and msg.fleet_name != self.fleet_name:
            self.node.get_logger().info(
                f'Ignoring request for fleet [{msg.fleet_name}]')
            return False
        return True

    # ------------------------------------------------------------------
    # Lane closure
    # ------------------------------------------------------------------
    def lane_request_cb(self, msg):
        if not self._for_this_fleet(msg):
            return
        if msg.open_lanes:
            self.node.get_logger().info(f'Opening lanes: {list(msg.open_lanes)}')
            self.fleet_handle.more().open_lanes(msg.open_lanes)
        if msg.close_lanes:
            self.node.get_logger().info(f'Closing lanes: {list(msg.close_lanes)}')
            self.fleet_handle.more().close_lanes(msg.close_lanes)

        self.closed_lanes.update(msg.close_lanes)
        # discard, not remove: opening a lane that was never closed is a
        # harmless no-op, and letting it raise would kill this callback and
        # with it every later lane request
        for lane in msg.open_lanes:
            self.closed_lanes.discard(lane)
        self.publish_closed_lanes()

    def publish_closed_lanes(self):
        msg = ClosedLanes()
        msg.fleet_name = self.fleet_name
        msg.closed_lanes = sorted(self.closed_lanes)
        self.closed_lanes_pub.publish(msg)

    # ------------------------------------------------------------------
    # Speed limits
    # ------------------------------------------------------------------
    def speed_limit_request_cb(self, msg):
        if not self._for_this_fleet(msg):
            return
        if msg.speed_limits:
            requests = [
                HandleSpeedLimit(
                    lane_index=limit.lane_index,
                    speed_limit=limit.speed_limit)
                for limit in msg.speed_limits
            ]
            self.node.get_logger().info(
                'Limiting lane speeds: '
                f'{[(x.lane_index, x.speed_limit) for x in msg.speed_limits]}')
            self.fleet_handle.more().limit_lane_speeds(requests)
            for limit in msg.speed_limits:
                self.speed_limited_lanes[limit.lane_index] = limit.speed_limit
        if msg.remove_limits:
            self.node.get_logger().info(
                f'Removing speed limits: {list(msg.remove_limits)}')
            self.fleet_handle.more().remove_speed_limits(msg.remove_limits)
            for lane in msg.remove_limits:
                self.speed_limited_lanes.pop(lane, None)

    # ------------------------------------------------------------------
    # Action execution
    # ------------------------------------------------------------------
    def mode_request_cb(self, msg):
        if not self._for_this_fleet(msg):
            return
        if not msg.robot_name:
            return
        if msg.mode.mode != RobotMode.MODE_IDLE:
            return
        robot = self.robots.get(msg.robot_name)
        if robot is None:
            self.node.get_logger().warn(
                f'Ignoring action notice for unknown robot [{msg.robot_name}]')
            return
        robot.finish_action()
