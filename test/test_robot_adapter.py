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
Unit tests for RobotAdapter with a mocked Nav2 bridge.

These tests exercise the EasyFullControl callback logic (navigate, stop,
update transitions) without RMF core or ROS 2 communication.
"""

import time
from unittest.mock import MagicMock

from toio_fleet_adapter.nav2_bridge import NAV_STATUS_ACTIVE
from toio_fleet_adapter.nav2_bridge import NAV_STATUS_FAILED
from toio_fleet_adapter.nav2_bridge import NAV_STATUS_SUCCEEDED
from toio_fleet_adapter.robot_adapter import RobotAdapter


def make_adapter(bridge=None):
    bridge = bridge or MagicMock()
    adapter = RobotAdapter(
        'toio1', MagicMock(), MagicMock(), bridge, MagicMock())
    adapter.update_handle = MagicMock()
    return adapter, bridge


def make_destination(position=(0.1, -0.1, 0.0)):
    destination = MagicMock()
    destination.position = list(position)
    destination.map = 'L1'
    destination.speed_limit = None
    destination.dock = None
    return destination


def wait_for_cmd_thread(adapter, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        thread = adapter.issue_cmd_thread
        if thread is not None and not thread.is_alive():
            return
        time.sleep(0.01)


def test_navigate_sends_goal_to_bridge():
    adapter, bridge = make_adapter()
    bridge.navigate.return_value = True
    execution = MagicMock()

    adapter.navigate(make_destination((0.16, -0.07, 0.5)), execution)
    wait_for_cmd_thread(adapter)

    bridge.navigate.assert_called_once_with(1, [0.16, -0.07, 0.5], None)
    assert adapter.execution is execution
    assert adapter.cmd_id == 1


def test_navigate_retries_until_bridge_accepts():
    adapter, bridge = make_adapter()
    bridge.navigate.side_effect = [False, False, True]
    adapter.navigate(make_destination(), MagicMock())
    wait_for_cmd_thread(adapter, timeout=5.0)
    assert bridge.navigate.call_count == 3


def test_update_finishes_execution_on_success():
    adapter, bridge = make_adapter()
    bridge.get_nav_status.return_value = NAV_STATUS_SUCCEEDED
    execution = MagicMock()
    adapter.execution = execution
    adapter.cmd_id = 3

    state = MagicMock()
    adapter.update(state)

    execution.finished.assert_called_once()
    assert adapter.execution is None
    # Idle robots report no activity identifier
    adapter.update_handle.update.assert_called_once_with(state, None)


def test_update_reports_activity_while_navigating():
    adapter, bridge = make_adapter()
    bridge.get_nav_status.return_value = NAV_STATUS_ACTIVE
    bridge.get_remaining_distance.return_value = 0.12
    execution = MagicMock()
    adapter.execution = execution

    state = MagicMock()
    adapter.update(state)

    execution.finished.assert_not_called()
    adapter.update_handle.update.assert_called_once_with(
        state, execution.identifier)


def test_update_retries_navigation_on_failure():
    adapter, bridge = make_adapter()
    bridge.get_nav_status.return_value = NAV_STATUS_FAILED
    bridge.navigate.return_value = True
    execution = MagicMock()
    adapter.execution = execution
    adapter.destination = make_destination((0.31, -0.23, -1.57))
    adapter.cmd_id = 4

    adapter.update(MagicMock())
    wait_for_cmd_thread(adapter)

    # A fresh cmd_id must be used so a stale Nav2 result cannot complete
    # the retried command
    assert adapter.cmd_id == 5
    bridge.navigate.assert_called_once_with(5, [0.31, -0.23, -1.57], None)
    execution.finished.assert_not_called()


def test_stop_cancels_only_matching_activity():
    adapter, bridge = make_adapter()
    bridge.stop.return_value = True
    execution = MagicMock()
    adapter.execution = execution
    adapter.cmd_id = 2

    other_activity = MagicMock()
    execution.identifier.is_same.return_value = False
    adapter.stop(other_activity)
    assert adapter.execution is execution
    bridge.stop.assert_not_called()

    matching_activity = MagicMock()
    execution.identifier.is_same.return_value = True
    adapter.stop(matching_activity)
    wait_for_cmd_thread(adapter)
    assert adapter.execution is None
    bridge.stop.assert_called_once_with(2)


def test_execute_action_finishes_immediately():
    adapter, _ = make_adapter()
    execution = MagicMock()
    adapter.execute_action('teleop', {}, execution)
    execution.finished.assert_called_once()


def run_action(adapter, category='delivery_pickup'):
    """Invoke the action callback and return the execution handle."""
    execution = MagicMock()
    adapter.execute_action(category, MagicMock(), execution)
    return execution


def fire_action_timer(adapter):
    """Run what the node's timer would have run."""
    callback = adapter.node.create_timer.call_args[0][1]
    callback()


def test_pickup_holds_the_robot_instead_of_finishing_at_once(adapter_env=None):
    adapter, bridge = make_adapter()

    execution = run_action(adapter, 'delivery_pickup')

    # a cube has no gripper, but the task still has to take some time
    execution.finished.assert_not_called()
    assert adapter.action_execution is execution
    duration = adapter.node.create_timer.call_args[0][0]
    assert duration == RobotAdapter.DEFAULT_ACTIONS['delivery_pickup'].duration


def test_pickup_finishes_when_the_hold_elapses():
    adapter, _ = make_adapter()
    execution = run_action(adapter, 'delivery_pickup')

    fire_action_timer(adapter)

    execution.finished.assert_called_once()
    assert adapter.action_execution is None


def test_pickup_and_dropoff_show_different_feedback():
    adapter, bridge = make_adapter()

    run_action(adapter, 'delivery_pickup')
    pickup = bridge.show_action_feedback.call_args[0]
    run_action(adapter, 'delivery_dropoff')
    dropoff = bridge.show_action_feedback.call_args[0]

    assert pickup[0] != dropoff[0], 'the two actions should look different'
    assert pickup[2] != dropoff[2], 'and sound different'
    # the light is timed to the hold, so nothing has to turn it off later
    assert pickup[1] == RobotAdapter.DEFAULT_ACTIONS[
        'delivery_pickup'].duration


def test_unknown_action_still_finishes_immediately():
    adapter, bridge = make_adapter()

    execution = run_action(adapter, 'teleop')

    # otherwise a task nobody implemented would stall forever
    execution.finished.assert_called_once()
    bridge.show_action_feedback.assert_not_called()


def test_stop_cancels_an_action_in_progress():
    adapter, _ = make_adapter()
    execution = run_action(adapter, 'delivery_pickup')

    adapter.stop(MagicMock())

    assert adapter.action_execution is None
    # the timer must not finish an execution that was stopped
    fire_action_timer(adapter)
    execution.finished.assert_not_called()


def test_action_settings_are_configurable():
    from toio_fleet_adapter.robot_adapter import ActionSettings
    bridge = MagicMock()
    adapter = RobotAdapter(
        'toio1', MagicMock(), MagicMock(), bridge, MagicMock(),
        action_settings={'delivery_pickup': ActionSettings(
            duration=0.5, color=(1.0, 0.0, 0.0), sound_id=3)})

    run_action(adapter, 'delivery_pickup')

    assert adapter.node.create_timer.call_args[0][0] == 0.5
    assert bridge.show_action_feedback.call_args[0] == (
        (1.0, 0.0, 0.0), 0.5, 3)
