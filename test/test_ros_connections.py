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

"""Tests for the fleet-wide lane / speed / action interfaces."""

import pytest
import rclpy
import rclpy.node
from rmf_fleet_msgs.msg import ClosedLanes
from rmf_fleet_msgs.msg import LaneRequest
from rmf_fleet_msgs.msg import ModeRequest
from rmf_fleet_msgs.msg import RobotMode
from rmf_fleet_msgs.msg import SpeedLimitedLane
from rmf_fleet_msgs.msg import SpeedLimitRequest

from toio_fleet_adapter.ros_connections import FleetRosInterfaces

FLEET = 'toio'


class FakeMore:
    """Records what the adapter asks the RMF fleet handle to do."""

    def __init__(self):
        self.fleet_name = FLEET
        self.opened = []
        self.closed = []
        self.limited = []
        self.limits_removed = []

    def open_lanes(self, lanes):
        self.opened.append(list(lanes))

    def close_lanes(self, lanes):
        self.closed.append(list(lanes))

    def limit_lane_speeds(self, requests):
        # rmf_adapter's SpeedLimitRequest binding exposes no readable
        # attributes, so only the number of requests can be checked here; the
        # lane/speed mapping is asserted through speed_limited_lanes
        self.limited.append(len(requests))

    def remove_speed_limits(self, lanes):
        self.limits_removed.append(list(lanes))


class FakeFleetHandle:

    def __init__(self):
        self._more = FakeMore()

    def more(self):
        return self._more


class FakeRobot:

    def __init__(self):
        self.finished = 0

    def finish_action(self):
        self.finished += 1
        return True


@pytest.fixture()
def ros_env():
    rclpy.init()
    node = rclpy.node.Node('ros_connections_under_test')
    handle = FakeFleetHandle()
    robots = {'toio1': FakeRobot()}
    interfaces = FleetRosInterfaces(node, handle, robots)
    yield interfaces, handle.more(), robots, node
    node.destroy_node()
    rclpy.shutdown()


def lane_request(close=(), open_=(), fleet=FLEET):
    msg = LaneRequest()
    msg.fleet_name = fleet
    msg.close_lanes = list(close)
    msg.open_lanes = list(open_)
    return msg


def test_close_then_open_tracks_state(ros_env):
    interfaces, more, _, _ = ros_env

    interfaces.lane_request_cb(lane_request(close=[6, 7]))
    assert more.closed == [[6, 7]]
    assert interfaces.closed_lanes == {6, 7}

    interfaces.lane_request_cb(lane_request(open_=[6]))
    assert more.opened == [[6]]
    assert interfaces.closed_lanes == {7}


def test_opening_a_lane_that_was_never_closed_is_harmless(ros_env):
    interfaces, more, _, _ = ros_env

    # rmf_demos uses set.remove here, which raises and kills the callback -
    # taking every later lane request with it
    interfaces.lane_request_cb(lane_request(open_=[3]))
    assert interfaces.closed_lanes == set()

    interfaces.lane_request_cb(lane_request(close=[6]))
    assert interfaces.closed_lanes == {6}
    assert more.closed == [[6]]


def test_requests_for_another_fleet_are_ignored(ros_env):
    interfaces, more, _, _ = ros_env

    interfaces.lane_request_cb(lane_request(close=[6], fleet='other'))
    assert more.closed == []
    assert interfaces.closed_lanes == set()

    limit = SpeedLimitRequest()
    limit.fleet_name = 'other'
    limit.speed_limits = [SpeedLimitedLane(lane_index=6, speed_limit=0.02)]
    interfaces.speed_limit_request_cb(limit)
    assert more.limited == []


def test_closed_lanes_are_published(ros_env):
    interfaces, _, _, node = ros_env
    received = []
    node.create_subscription(
        ClosedLanes, 'closed_lanes', lambda msg: received.append(msg),
        qos_profile=interfaces.closed_lanes_pub.qos_profile)

    interfaces.lane_request_cb(lane_request(close=[7, 6]))
    rclpy.spin_once(node, timeout_sec=1.0)

    assert received, 'no ClosedLanes message was published'
    assert received[-1].fleet_name == FLEET
    assert list(received[-1].closed_lanes) == [6, 7]


def test_speed_limits_are_applied_and_removed(ros_env):
    interfaces, more, _, _ = ros_env

    msg = SpeedLimitRequest()
    msg.fleet_name = FLEET
    msg.speed_limits = [
        SpeedLimitedLane(lane_index=6, speed_limit=0.02),
        SpeedLimitedLane(lane_index=7, speed_limit=0.03),
    ]
    interfaces.speed_limit_request_cb(msg)
    assert more.limited == [2]
    assert interfaces.speed_limited_lanes == {6: 0.02, 7: 0.03}

    removal = SpeedLimitRequest()
    removal.fleet_name = FLEET
    removal.remove_limits = [6]
    interfaces.speed_limit_request_cb(removal)
    assert more.limits_removed == [[6]]
    assert interfaces.speed_limited_lanes == {7: 0.03}


def test_action_notice_finishes_the_named_robot(ros_env):
    interfaces, _, robots, _ = ros_env

    msg = ModeRequest()
    msg.fleet_name = FLEET
    msg.robot_name = 'toio1'
    msg.mode.mode = RobotMode.MODE_IDLE
    interfaces.mode_request_cb(msg)
    assert robots['toio1'].finished == 1

    # An unknown robot must not raise, and a non-idle mode is not a finish
    msg.robot_name = 'toio9'
    interfaces.mode_request_cb(msg)
    msg.robot_name = 'toio1'
    msg.mode.mode = RobotMode.MODE_MOVING
    interfaces.mode_request_cb(msg)
    assert robots['toio1'].finished == 1
