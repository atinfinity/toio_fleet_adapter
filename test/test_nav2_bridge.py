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
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Twist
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
# A dock server from an earlier test stays discoverable for a while after
# its context is shut down, so the "no server" cases use a name that never
# had one rather than racing against DDS
NS_NO_DOCK = 'toio_test_no_dock'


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


class MockDockServer:
    """Stand-in for toio_ros2's dock_to_pose action server."""

    def __init__(self, node):
        self.behavior = 'succeed'
        self.hold_event = threading.Event()
        self.goals = []
        self.cancelled = False
        self._server = ActionServer(
            node,
            NavigateToPose,
            f'/{NS}/dock_to_pose',
            execute_callback=self._execute,
            cancel_callback=self._cancel,
        )

    def _cancel(self, goal):
        self.cancelled = True
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        self.goals.append(goal_handle.request)
        if self.behavior == 'hold':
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


@pytest.fixture()
def dock_server(ros_env):
    """Opt-in dock server, so the no-server path stays testable."""
    _, helper, _ = ros_env
    server = MockDockServer(helper)
    yield server
    server.hold_event.set()


def wait_until(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def make_bridge(node, namespace=NS, **kwargs):
    return ToioNav2Bridge(node, 'toio_test', namespace, **kwargs)


def pose_msg(x, y, yaw):
    msg = PoseStamped()
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.orientation.w = math.cos(yaw / 2.0)
    return msg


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


def collect_cmd_vel(helper):
    """Subscribe to the escape cmd_vel stream and return the received list."""
    received = []
    helper.create_subscription(
        Twist, f'/{NS}/cmd_vel', lambda msg: received.append(msg), 10)
    return received


def fail_until_escape(bridge, server, cmd_id_start=1):
    """Drive enough failed goals to trip the escape threshold."""
    server.behavior = 'abort'
    for i in range(bridge.escape_after_failures):
        cmd_id = cmd_id_start + i
        assert bridge.navigate(cmd_id, [0.1, -0.1, 0.0]) is True
        assert wait_until(
            lambda: bridge.get_nav_status(cmd_id) == NAV_STATUS_FAILED)


def test_escape_reverses_after_repeated_failures(ros_env):
    node, helper, server = ros_env
    bridge = make_bridge(node, escape_duration=0.5)
    bridge._pose_cb(pose_msg(0.15, -0.10, 0.0))
    received = collect_cmd_vel(helper)

    fail_until_escape(bridge, server)

    assert wait_until(lambda: len(received) > 0)
    assert received[0].linear.x == pytest.approx(-bridge.escape_speed)
    # The drive ends by itself and leaves the robot stopped. is_escaping()
    # goes false the instant the stop is published, so waiting on that alone
    # can run the assertion while the stop is still in flight.
    assert wait_until(
        lambda: received[-1].linear.x == pytest.approx(0.0), timeout=3.0)
    assert not bridge.is_escaping()


def test_escape_waits_for_the_failure_threshold(ros_env):
    node, helper, server = ros_env
    bridge = make_bridge(node, escape_after_failures=2, escape_duration=0.5)
    bridge._pose_cb(pose_msg(0.15, -0.10, 0.0))
    received = collect_cmd_vel(helper)

    server.behavior = 'abort'
    assert bridge.navigate(1, [0.1, -0.1, 0.0]) is True
    assert wait_until(lambda: bridge.get_nav_status(1) == NAV_STATUS_FAILED)

    # One failure is not enough; a single abort is not necessarily a robot
    # that is stuck
    time.sleep(0.5)
    assert received == []
    assert not bridge.is_escaping()


def test_escape_does_not_leave_the_mat(ros_env):
    node, helper, server = ros_env
    # Facing +x at the right-hand edge: reversing goes to x = 0.021, outside
    bridge = make_bridge(
        node, escape_duration=0.5, escape_bounds=[0.023, -0.177, 0.277, -0.023])
    bridge._pose_cb(pose_msg(0.046, -0.10, 0.0))
    received = collect_cmd_vel(helper)

    fail_until_escape(bridge, server)

    time.sleep(0.5)
    assert received == []
    assert not bridge.is_escaping()


def test_escape_stops_without_a_fresh_pose(ros_env):
    node, helper, server = ros_env
    bridge = make_bridge(node, escape_duration=0.5)
    received = collect_cmd_vel(helper)

    # No pose was ever received, so where reversing ends up is unknown
    fail_until_escape(bridge, server)

    time.sleep(0.5)
    assert received == []
    assert not bridge.is_escaping()


class FakeTfBuffer:
    """Minimal TF source: the map -> base_frame transform used in simulation."""

    def __init__(self, x, y, yaw):
        self.transform = TransformStamped()
        self.transform.transform.translation.x = x
        self.transform.transform.translation.y = y
        self.transform.transform.rotation.z = math.sin(yaw / 2.0)
        self.transform.transform.rotation.w = math.cos(yaw / 2.0)

    def lookup_transform(self, target, source, time):
        return self.transform


def test_escape_works_off_the_tf_fallback(ros_env):
    node, helper, server = ros_env
    # Simulation publishes no toio/pose at all: the position comes from TF,
    # and checking the pose topic alone would skip every escape
    bridge = make_bridge(
        node, escape_after_failures=1, escape_duration=0.5,
        tf_buffer=FakeTfBuffer(0.15, -0.10, 0.0))
    received = collect_cmd_vel(helper)

    server.behavior = 'abort'
    assert bridge.navigate(1, [0.1, -0.1, 0.0]) is True
    assert wait_until(lambda: bridge.get_nav_status(1) == NAV_STATUS_FAILED)

    assert wait_until(lambda: len(received) > 0)
    assert received[0].linear.x == pytest.approx(-bridge.escape_speed)


def test_escape_budget_is_capped_and_reset_by_success(ros_env):
    node, _, server = ros_env
    bridge = make_bridge(
        node, escape_after_failures=1, escape_max_attempts=1,
        escape_duration=0.2)
    bridge._pose_cb(pose_msg(0.15, -0.10, 0.0))

    server.behavior = 'abort'
    assert bridge.navigate(1, [0.1, -0.1, 0.0]) is True
    assert wait_until(lambda: bridge.get_nav_status(1) == NAV_STATUS_FAILED)
    assert wait_until(lambda: bridge._escapes_done == 1)
    assert wait_until(lambda: not bridge.is_escaping(), timeout=3.0)

    # Budget spent: a further failure must not drive again
    assert bridge.navigate(2, [0.1, -0.1, 0.0]) is True
    assert wait_until(lambda: bridge.get_nav_status(2) == NAV_STATUS_FAILED)
    time.sleep(0.4)
    assert bridge._escapes_done == 1

    # Reaching a goal means the robot is free again, so the budget comes back
    server.behavior = 'succeed'
    assert bridge.navigate(3, [0.1, -0.1, 0.0]) is True
    assert wait_until(
        lambda: bridge.get_nav_status(3) == NAV_STATUS_SUCCEEDED)
    assert bridge._escapes_done == 0


def test_navigate_defers_while_escaping(ros_env):
    node, _, server = ros_env
    bridge = make_bridge(node, escape_after_failures=1, escape_duration=1.0)
    bridge._pose_cb(pose_msg(0.15, -0.10, 0.0))

    server.behavior = 'abort'
    assert bridge.navigate(1, [0.1, -0.1, 0.0]) is True
    assert wait_until(lambda: bridge.is_escaping())

    # The caller re-issues a failed goal right away. Accepting it here would
    # cut the escape short and the robot would stay stuck.
    assert bridge.navigate(2, [0.1, -0.1, 0.0]) is False
    assert bridge.is_escaping()

    server.behavior = 'succeed'
    assert wait_until(lambda: not bridge.is_escaping(), timeout=3.0)
    assert bridge.navigate(3, [0.1, -0.1, 0.0]) is True


def test_stop_ends_an_escape_drive(ros_env):
    node, _, server = ros_env
    bridge = make_bridge(node, escape_after_failures=1, escape_duration=5.0)
    bridge._pose_cb(pose_msg(0.15, -0.10, 0.0))

    server.behavior = 'abort'
    assert bridge.navigate(1, [0.1, -0.1, 0.0]) is True
    assert wait_until(lambda: bridge.is_escaping())

    bridge.stop(1)
    assert not bridge.is_escaping()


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


# --------------------------------------------------------------------------
# Docking (toio_fleet_adapter#3)
# --------------------------------------------------------------------------
def test_has_dock_server_reports_presence(ros_env, dock_server):
    node, _, _ = ros_env
    bridge = make_bridge(node)
    assert wait_until(bridge.has_dock_server)


def test_has_dock_server_reports_absence(ros_env):
    node, _, _ = ros_env
    bridge = make_bridge(node, NS_NO_DOCK, dock_server_timeout=0.2)
    assert bridge.has_dock_server() is False


def test_has_dock_server_caches_a_negative_probe(ros_env):
    node, _, _ = ros_env
    bridge = make_bridge(node, NS_NO_DOCK, dock_server_timeout=1.0)
    assert bridge.has_dock_server() is False

    # a simulation run docks often, and each probe would otherwise block
    # the update thread for the whole timeout
    started = time.monotonic()
    assert bridge.has_dock_server() is False
    assert time.monotonic() - started < 0.2


def test_dock_success_updates_status(ros_env, dock_server):
    node, _, _ = ros_env
    bridge = make_bridge(node)
    dock_server.behavior = 'succeed'
    assert wait_until(bridge.has_dock_server)

    assert bridge.dock(1, [0.05, -0.10, 2.7611]) is True
    assert wait_until(
        lambda: bridge.get_dock_status(1) == NAV_STATUS_SUCCEEDED)

    goal = dock_server.goals[0]
    assert goal.pose.header.frame_id == 'map'
    assert goal.pose.pose.position.x == pytest.approx(0.05)
    assert goal.pose.pose.position.y == pytest.approx(-0.10)
    yaw = 2.0 * math.atan2(
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w)
    assert yaw == pytest.approx(2.7611)


def test_dock_abort_reports_failure(ros_env, dock_server):
    node, _, _ = ros_env
    bridge = make_bridge(node)
    dock_server.behavior = 'abort'
    assert wait_until(bridge.has_dock_server)

    assert bridge.dock(1, [0.05, -0.10, 0.0]) is True
    assert wait_until(lambda: bridge.get_dock_status(1) == NAV_STATUS_FAILED)


def test_dock_without_a_server_fails_fast(ros_env):
    node, _, _ = ros_env
    bridge = make_bridge(node, NS_NO_DOCK)

    # True rather than False: the caller's retry loop never gives up, and
    # the robot has already arrived, so this is a failed refinement
    started = time.monotonic()
    assert bridge.dock(1, [0.05, -0.10, 0.0]) is True
    assert time.monotonic() - started < 1.0
    assert bridge.get_dock_status(1) == NAV_STATUS_FAILED


def test_stop_cancels_an_active_dock(ros_env, dock_server):
    node, _, _ = ros_env
    bridge = make_bridge(node)
    dock_server.behavior = 'hold'
    assert wait_until(bridge.has_dock_server)

    assert bridge.dock(1, [0.05, -0.10, 0.0]) is True
    assert wait_until(lambda: len(dock_server.goals) == 1)

    assert bridge.stop(1) is True
    # only the dock cancel stops a target motion: it runs inside the cube,
    # where cmd_vel going silent does not reach it
    assert wait_until(lambda: dock_server.cancelled)
    time.sleep(0.5)
    assert bridge.get_dock_status(1) == NAV_STATUS_ACTIVE


def test_dock_failure_does_not_trigger_an_escape(ros_env, dock_server):
    node, helper, _ = ros_env
    bridge = make_bridge(node)
    received = collect_cmd_vel(helper)
    dock_server.behavior = 'abort'
    assert wait_until(bridge.has_dock_server)

    for cmd_id in range(1, bridge.escape_after_failures + 2):
        assert bridge.dock(cmd_id, [0.05, -0.10, 0.0]) is True
        assert wait_until(
            lambda: bridge.get_dock_status(cmd_id) == NAV_STATUS_FAILED)

    # the escape drive is for a robot Nav2 cannot plan out of; reversing off
    # a charger because the cube lost its Position ID would only make it worse
    time.sleep(0.5)
    assert received == []


def test_dock_failure_leaves_the_nav_status_alone(ros_env, dock_server):
    node, _, server = ros_env
    bridge = make_bridge(node)
    server.behavior = 'succeed'
    dock_server.behavior = 'abort'
    assert wait_until(bridge.has_dock_server)

    assert bridge.navigate(1, [0.05, -0.10, 0.0]) is True
    assert wait_until(
        lambda: bridge.get_nav_status(1) == NAV_STATUS_SUCCEEDED)
    assert bridge.dock(1, [0.05, -0.10, 0.0]) is True
    assert wait_until(lambda: bridge.get_dock_status(1) == NAV_STATUS_FAILED)

    assert bridge.get_nav_status(1) == NAV_STATUS_SUCCEEDED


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


def test_has_ever_reported_tracks_the_first_position(ros_env):
    node, helper, _ = ros_env
    bridge = make_bridge(node, pose_timeout=0.2)
    pose_pub = helper.create_publisher(PoseStamped, f'/{NS}/toio/pose', 10)

    # Configured but never on the mat: no position, never reported
    assert bridge.get_data() is None
    assert bridge.has_ever_reported() is False

    pose_pub.publish(pose_msg(0.1, -0.1, 0.0))
    assert wait_until(lambda: bridge.get_data() is not None)
    assert bridge.has_ever_reported() is True

    # Seen and then lost (BLE drop, lifted off the mat): the position goes
    # stale but the robot keeps counting as one that could be anywhere
    assert wait_until(lambda: bridge.get_data() is None, timeout=2.0)
    assert bridge.has_ever_reported() is True


def test_has_ever_reported_counts_the_tf_fallback(ros_env):
    node, _, _ = ros_env
    bridge = make_bridge(node, tf_buffer=FakeTfBuffer(0.15, -0.10, 0.0))

    assert bridge.has_ever_reported() is False
    assert bridge.get_data() is not None
    assert bridge.has_ever_reported() is True
