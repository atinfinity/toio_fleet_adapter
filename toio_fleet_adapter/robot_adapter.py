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

"""RMF EasyFullControl robot adapter for a single toio cube."""

from dataclasses import dataclass
import threading

import rmf_adapter.easy_full_control as rmf_easy

from .nav2_bridge import NAV_STATUS_FAILED
from .nav2_bridge import NAV_STATUS_SUCCEEDED


@dataclass
class ActionSettings:
    """How long an action holds the robot, and what it shows while it does."""

    duration: float
    color: tuple
    sound_id: int


class RobotAdapter:
    """Implements the EasyFullControl callbacks for one robot."""

    # Feedback for the actions this fleet performs. A cube cannot carry
    # anything, so these hold position and show what is happening instead.
    DEFAULT_ACTIONS = {
        'delivery_pickup': ActionSettings(
            duration=3.0, color=(0.0, 1.0, 0.0), sound_id=6),
        'delivery_dropoff': ActionSettings(
            duration=3.0, color=(0.0, 0.0, 1.0), sound_id=7),
    }

    def __init__(self, name, configuration, node, bridge, fleet_handle,
                 wait_for_action_notice=False, action_settings=None):
        self.name = name
        self.configuration = configuration
        self.node = node
        self.bridge = bridge
        self.fleet_handle = fleet_handle
        self.update_handle = None
        self.execution = None
        self.destination = None
        self.cmd_id = 0
        self.issue_cmd_thread = None
        self.cancel_cmd_event = threading.Event()
        # This fleet declares no performable actions, so an action that is
        # requested anyway has nothing to run and finishes immediately -
        # otherwise the task would stall with no way to complete it. Set this
        # when something external drives the action and reports back on
        # action_execution_notice.
        self.wait_for_action_notice = wait_for_action_notice
        self.action_execution = None
        self.action_settings = action_settings or dict(self.DEFAULT_ACTIONS)
        self.action_handlers = {
            category: self.run_timed_action
            for category in self.action_settings
        }
        self._action_timer = None

    def make_callbacks(self):
        return rmf_easy.RobotCallbacks(
            lambda destination, execution: self.navigate(
                destination, execution),
            lambda activity: self.stop(activity),
            lambda category, description, execution: self.execute_action(
                category, description, execution),
        )

    # ------------------------------------------------------------------
    # EasyFullControl callbacks
    # ------------------------------------------------------------------
    def navigate(self, destination, execution):
        self.cmd_id += 1
        self.execution = execution
        self.destination = destination
        self.node.get_logger().info(
            f'Commanding [{self.name}] to navigate to '
            f'{destination.position} on map [{destination.map}]: '
            f'cmd_id {self.cmd_id}')

        # RMF and Nav2 share the same map frame, so the destination
        # position is forwarded unchanged
        self.attempt_cmd_until_success(
            cmd=self.bridge.navigate,
            args=(self.cmd_id, destination.position, destination.speed_limit))

    def stop(self, activity):
        # An action in progress is an execution too, and its timer would
        # otherwise finish it after the stop
        if self.action_execution is not None:
            self._cancel_action_timer()
            self.action_execution = None
        if self.execution is not None:
            if self.execution.identifier.is_same(activity):
                self.execution = None
                self.destination = None
                self.attempt_cmd_until_success(
                    cmd=self.bridge.stop, args=(self.cmd_id,))

    def execute_action(self, category, description, execution):
        handler = self.action_handlers.get(category)
        if handler is not None:
            handler(category, execution)
            return

        if not self.wait_for_action_notice:
            self.node.get_logger().warn(
                f'[{self.name}] execute_action [{category}] is not '
                'implemented; finishing immediately')
            execution.finished()
            return
        self.node.get_logger().info(
            f'[{self.name}] execute_action [{category}]; waiting for an '
            'action_execution_notice to finish it')
        self.action_execution = execution

    def run_timed_action(self, category, execution):
        """
        Hold the robot at the waypoint for a while, with feedback.

        A toio cube has no gripper, so a pickup or dropoff cannot actually
        move a payload. Standing still for a moment with the indicator lit
        and a chime is the honest stand-in: the task progresses, and a
        bystander can see which robot is doing what.
        """
        settings = self.action_settings[category]
        self.node.get_logger().info(
            f'[{self.name}] {category}: holding for '
            f'{settings.duration}s')

        self.bridge.show_action_feedback(
            settings.color, settings.duration, settings.sound_id)

        self.action_execution = execution
        # A timer rather than a sleep: this runs on the executor thread that
        # also serves the robot's subscriptions, so blocking it would stop
        # the position updates RMF needs while the action is in progress
        self._action_timer = self.node.create_timer(
            settings.duration, lambda: self._finish_timed_action(category))

    def _finish_timed_action(self, category):
        self._cancel_action_timer()
        if self.finish_action():
            self.node.get_logger().info(f'[{self.name}] {category} done')

    def _cancel_action_timer(self):
        timer = self._action_timer
        self._action_timer = None
        if timer is not None:
            timer.cancel()
            self.node.destroy_timer(timer)

    def finish_action(self):
        """Complete the action this robot is running, if any."""
        execution = self.action_execution
        if execution is None:
            return False
        self.action_execution = None
        execution.finished()
        self.node.get_logger().info(f'[{self.name}] action finished')
        return True

    # ------------------------------------------------------------------
    # Update loop
    # ------------------------------------------------------------------
    def update(self, state):
        activity_identifier = None
        if self.execution is not None:
            status = self.bridge.get_nav_status(self.cmd_id)
            if status == NAV_STATUS_SUCCEEDED:
                self.execution.finished()
                self.execution = None
                self.destination = None
            elif status == NAV_STATUS_FAILED:
                # Nav2 aborted or rejected the goal: re-issue it so a
                # transient failure does not strand the task
                self.node.get_logger().warn(
                    f'[{self.name}] Nav2 goal failed for cmd_id '
                    f'{self.cmd_id}; retrying')
                self.cmd_id += 1
                self.attempt_cmd_until_success(
                    cmd=self.bridge.navigate,
                    args=(
                        self.cmd_id,
                        self.destination.position,
                        self.destination.speed_limit,
                    ))
                activity_identifier = self.execution.identifier
            else:
                remaining = self.bridge.get_remaining_distance()
                if remaining is not None:
                    self.node.get_logger().debug(
                        f'[{self.name}] cmd_id {self.cmd_id}: '
                        f'{remaining:.3f} m remaining',
                        throttle_duration_sec=2.0)
                activity_identifier = self.execution.identifier

        self.update_handle.update(state, activity_identifier)

    # ------------------------------------------------------------------
    # Helpers (same pattern as rmf_demos_fleet_adapter)
    # ------------------------------------------------------------------
    def attempt_cmd_until_success(self, cmd, args):
        self.cancel_cmd_attempt()

        def loop():
            while not cmd(*args):
                self.node.get_logger().warn(
                    f'Failed to issue command to robot {self.name}; '
                    'retrying...')
                if self.cancel_cmd_event.wait(1.0):
                    break

        self.issue_cmd_thread = threading.Thread(target=loop, args=())
        self.issue_cmd_thread.start()

    def cancel_cmd_attempt(self):
        if self.issue_cmd_thread is not None:
            self.cancel_cmd_event.set()
            if self.issue_cmd_thread.is_alive():
                self.issue_cmd_thread.join()
                self.issue_cmd_thread = None
        self.cancel_cmd_event.clear()
