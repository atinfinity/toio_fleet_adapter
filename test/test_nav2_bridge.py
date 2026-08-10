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
Integration-style tests for ToioNav2Bridge with a mock Nav2 action server.

A NavigateToPose action server runs in the same process; its behavior
(succeed / abort) is controlled per test to verify the bridge's command
status tracking, supersede handling and state reporting.
"""

import math
import threading
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import pytest
import rclpy
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import BatteryState

from toio_fleet_adapter.nav2_bridge import NAV_STATUS_ACTIVE
from toio_fleet_adapter.nav2_bridge import NAV_STATUS_FAILED
from toio_fleet_adapter.nav2_bridge import NAV_STATUS_SUCCEEDED
from toio_fleet_adapter.nav2_bridge import ToioNav2Bridge

NS = 'toio_test'


class MockNavServer:
    """NavigateToPose server whose result behavior is set per test."""

    def __init__(self, node):
        self.behavior = 'succeed'
        self.hold_event = threading.Event()
        self.goals = []
        self._server = ActionServer(
            node,
            NavigateToPose,
            f'/{NS}/navigate_to_pose',
            execute_callback=self._execute,
            cancel_callback=lambda goal: CancelResponse.ACCEPT,
        )

    def _execute(self, goal_handle):
        self.goals.append(goal_handle.request)
        if self.behavior == 'hold':
            # Wait until the test releases the goal or it gets cancelled
            while not self.hold_event.wait(0.05):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return NavigateToPose.Result()
        if self.behavior == 'abort':
            goal_handle.abort()
        else:
            goal_handle.succeed()
        return NavigateToPose.Result()


@pytest.fixture()
def ros_env():
    rclpy.init()
    node = rclpy.node.Node('bridge_under_test')
    helper = rclpy.node.Node('test_helper')
    server = MockNavServer(helper)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    executor.add_node(helper)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    yield node, helper, server
    server.hold_event.set()
    executor.shutdown(timeout_sec=2.0)
    node.destroy_node()
    helper.destroy_node()
    rclpy.shutdown()
    spin_thread.join(timeout=2.0)


def wait_until(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def make_bridge(node, **kwargs):
    return ToioNav2Bridge(node, 'toio_test', NS, **kwargs)


def test_navigate_success_updates_status(ros_env):
    node, _, server = ros_env
    bridge = make_bridge(node)
    server.behavior = 'succeed'

    assert bridge.navigate(1, [0.16, -0.07, 0.5]) is True
    assert wait_until(
        lambda: bridge.get_nav_status(1) == NAV_STATUS_SUCCEEDED)

    goal = server.goals[0]
    assert goal.pose.header.frame_id == 'map'
    assert goal.pose.pose.position.x == pytest.approx(0.16)
    assert goal.pose.pose.position.y == pytest.approx(-0.07)
    yaw = 2.0 * math.atan2(
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w)
    assert yaw == pytest.approx(0.5)


def test_navigate_abort_reports_failure(ros_env):
    node, _, server = ros_env
    bridge = make_bridge(node)
    server.behavior = 'abort'

    assert bridge.navigate(1, [0.1, -0.1, 0.0]) is True
    assert wait_until(lambda: bridge.get_nav_status(1) == NAV_STATUS_FAILED)


def test_new_command_supersedes_old_goal(ros_env):
    node, _, server = ros_env
    bridge = make_bridge(node)
    server.behavior = 'hold'

    assert bridge.navigate(1, [0.1, -0.1, 0.0]) is True
    assert wait_until(lambda: len(server.goals) == 1)

    server.behavior = 'succeed'
    assert bridge.navigate(2, [0.2, -0.2, 0.0]) is True
    server.hold_event.set()

    assert wait_until(
        lambda: bridge.get_nav_status(2) == NAV_STATUS_SUCCEEDED)
    # The superseded command must never report completion
    assert bridge.get_nav_status(1) == NAV_STATUS_ACTIVE


def test_stop_cancels_active_goal(ros_env):
    node, _, server = ros_env
    bridge = make_bridge(node)
    server.behavior = 'hold'

    assert bridge.navigate(1, [0.1, -0.1, 0.0]) is True
    assert wait_until(lambda: len(server.goals) == 1)

    assert bridge.stop(1) is True
    # The cancelled goal must stay incomplete (never succeeded)
    time.sleep(0.5)
    assert bridge.get_nav_status(1) == NAV_STATUS_ACTIVE


def test_get_data_uses_pose_topic_and_battery(ros_env):
    node, helper, _ = ros_env
    bridge = make_bridge(node)
    assert bridge.get_data() is None

    pose_pub = helper.create_publisher(PoseStamped, f'/{NS}/toio/pose', 10)
    battery_pub = helper.create_publisher(
        BatteryState, f'/{NS}/toio/battery_state', 10)

    def publish():
        msg = PoseStamped()
        msg.pose.position.x = 0.2
        msg.pose.position.y = -0.1
        msg.pose.orientation.z = math.sin(0.25)
        msg.pose.orientation.w = math.cos(0.25)
        pose_pub.publish(msg)
        battery_pub.publish(BatteryState(percentage=0.5))

    def pose_and_battery_arrived():
        # Republish on every attempt. get_data() turns non-None as soon as
        # the pose arrives, so waiting on that alone can read the default
        # battery level while the BatteryState is still in flight - or after
        # it was dropped for being published before the subscription matched.
        publish()
        data = bridge.get_data()
        return data is not None and data.battery_soc == pytest.approx(0.5)

    assert wait_until(pose_and_battery_arrived)

    data = bridge.get_data()
    assert data.map == 'L1'
    assert data.position[0] == pytest.approx(0.2)
    assert data.position[1] == pytest.approx(-0.1)
    assert data.position[2] == pytest.approx(0.5)
    assert data.battery_soc == pytest.approx(0.5)


def test_get_data_goes_stale_without_updates(ros_env):
    node, helper, _ = ros_env
    bridge = make_bridge(node, pose_timeout=0.3)

    pose_pub = helper.create_publisher(PoseStamped, f'/{NS}/toio/pose', 10)

    def pose_arrived():
        # A single publish can be dropped before the subscription matches
        pose_pub.publish(PoseStamped())
        return bridge.get_data() is not None

    assert wait_until(pose_arrived)

    # Without a TF fallback the data must go stale after pose_timeout
    assert wait_until(lambda: bridge.get_data() is None, timeout=2.0)
