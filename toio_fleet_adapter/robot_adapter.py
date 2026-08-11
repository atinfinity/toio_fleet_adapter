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

import threading

import rmf_adapter.easy_full_control as rmf_easy

from .nav2_bridge import NAV_STATUS_FAILED
from .nav2_bridge import NAV_STATUS_SUCCEEDED


class RobotAdapter:
    """Implements the EasyFullControl callbacks for one robot."""

    def __init__(self, name, configuration, node, bridge, fleet_handle,
                 wait_for_action_notice=False):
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
        if self.execution is not None:
            if self.execution.identifier.is_same(activity):
                self.execution = None
                self.destination = None
                self.attempt_cmd_until_success(
                    cmd=self.bridge.stop, args=(self.cmd_id,))

    def execute_action(self, category, description, execution):
        # No custom actions yet (future: LED, chime, spin demos).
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
