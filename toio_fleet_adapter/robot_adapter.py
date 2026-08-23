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
import math
import threading
import time

import rmf_adapter.easy_full_control as rmf_easy

from .nav2_bridge import NAV_STATUS_FAILED
from .nav2_bridge import NAV_STATUS_SUCCEEDED

# Phases of a docking command. RMF has no separate dock callback: a lane
# with a Dock event arrives at navigate() with destination.dock set, and the
# whole lane traversal is ours to split into a Nav2 approach and the cube's
# own precise positioning.
DOCK_PHASE_APPROACH = 'approach'
DOCK_PHASE_DOCKING = 'docking'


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
                 wait_for_action_notice=False, action_settings=None,
                 dock_enabled=True, dock_override_schedule=False,
                 dock_hold=10.0, dock_peer_clearance=0.05,
                 peer_positions=None, retry_initial_delay=1.0,
                 retry_max_delay=5.0, retry_backoff=2.0):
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
        # Re-issue of a failed Nav2 goal. The first retry is immediate (a
        # transient failure should not stall the task), every further
        # consecutive failure waits retry_delay, which grows by retry_backoff
        # up to retry_max_delay. Without this a goal that Nav2 keeps
        # rejecting - e.g. one sitting inside a peer's costmap - was resent
        # at the update rate, ~10 Hz (toio_fleet_adapter#21).
        self.retry_initial_delay = retry_initial_delay
        self.retry_max_delay = retry_max_delay
        self.retry_backoff = retry_backoff
        self._retry_delay = 0.0
        self._retry_at = None
        self.cancel_cmd_event = threading.Event()
        # Docking. dock_phase and dock_stubbornness are written from the RMF
        # worker thread (navigate/stop) and read from the update loop, the
        # same way self.execution and self.destination already are.
        self.dock_enabled = dock_enabled
        self.dock_override_schedule = dock_override_schedule
        self.dock_hold = dock_hold
        self.dock_peer_clearance = dock_peer_clearance
        # Returns the other robots' positions, or None when this fleet has
        # no way to know them (then docking is only as safe as the map)
        self.peer_positions = peer_positions
        self.dock_phase = None
        self.dock_stubbornness = None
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
        # `dock` is a read-only property on the binding, not a method
        dock_name = destination.dock if self.dock_enabled else None
        self.dock_phase = DOCK_PHASE_APPROACH if dock_name else None
        self._retry_delay = 0.0
        self._retry_at = None
        # Defensive: a command superseded without a stop() would otherwise
        # leave peers planning around a reservation nobody is using
        self._release_dock_stubbornness()
        self.node.get_logger().info(
            f'Commanding [{self.name}] to navigate to '
            f'{destination.position} on map [{destination.map}]: '
            f'cmd_id {self.cmd_id}'
            + (f' (dock [{dock_name}])' if dock_name else ''))

        # RMF and Nav2 share the same map frame, so the destination
        # position is forwarded unchanged. For a dock this is phase one:
        # RMF hands us the dock lane's exit waypoint, so the approach is the
        # same Nav2 goal either way.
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
                # Released before the cancel: the dock is over either way
                self._release_dock_stubbornness()
                self.dock_phase = None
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
            if self.dock_phase == DOCK_PHASE_DOCKING:
                activity_identifier = self._update_docking()
            else:
                activity_identifier = self._update_navigating()

        self.update_handle.update(state, activity_identifier)

    def _update_navigating(self):
        status = self.bridge.get_nav_status(self.cmd_id)
        if status == NAV_STATUS_SUCCEEDED:
            if self.dock_phase == DOCK_PHASE_APPROACH and self._start_docking():
                return self.execution.identifier
            self._finish_execution()
            return None
        if status == NAV_STATUS_FAILED:
            # Nav2 aborted or rejected the goal: re-issue it so a
            # transient failure does not strand the task, but back off
            # between consecutive failures instead of hammering Nav2
            now = time.monotonic()
            if self._retry_at is None:
                self._retry_at = now + self._retry_delay
                self.node.get_logger().warn(
                    f'[{self.name}] Nav2 goal failed for cmd_id '
                    f'{self.cmd_id}; retrying'
                    + (f' in {self._retry_delay:.1f} s'
                       if self._retry_delay > 0 else ''))
            if now < self._retry_at:
                return self.execution.identifier
            self._retry_at = None
            self._retry_delay = min(
                max(self.retry_initial_delay,
                    self._retry_delay * self.retry_backoff),
                self.retry_max_delay)
            self.cmd_id += 1
            self.attempt_cmd_until_success(
                cmd=self.bridge.navigate,
                args=(
                    self.cmd_id,
                    self.destination.position,
                    self.destination.speed_limit,
                ))
            return self.execution.identifier
        remaining = self.bridge.get_remaining_distance()
        if remaining is not None:
            self.node.get_logger().debug(
                f'[{self.name}] cmd_id {self.cmd_id}: '
                f'{remaining:.3f} m remaining',
                throttle_duration_sec=2.0)
        return self.execution.identifier

    def _update_docking(self):
        # The Nav2 status is deliberately not consulted here. It still reads
        # SUCCEEDED from the approach, and a late failure (a cancel result
        # racing in) would re-issue the Nav2 goal and drive the cube away
        # from the pose it is in the middle of settling onto.
        status = self.bridge.get_dock_status(self.cmd_id)
        if status == NAV_STATUS_SUCCEEDED:
            self.node.get_logger().info(
                f'[{self.name}] dock complete for cmd_id {self.cmd_id}')
            self._finish_execution()
            return None
        if status == NAV_STATUS_FAILED:
            # Not retried, and not failed to RMF: the approach already put
            # the robot on the waypoint, so this is a lost refinement rather
            # than a lost command. Stranding the task would be worse than
            # arriving with the Nav2 tolerance.
            self.node.get_logger().warn(
                f'[{self.name}] dock failed for cmd_id {self.cmd_id}; '
                'completing on the Nav2 result alone')
            self._finish_execution()
            return None
        return self.execution.identifier

    def _start_docking(self):
        """Begin the precise positioning phase; False if it is unavailable."""
        if not self.bridge.has_dock_server():
            # Simulation, or hardware running a toio_ros2 without the dock
            # action. Completing here rather than retrying: the robot has
            # arrived, and attempt_cmd_until_success would never give up.
            # Throttled to the bridge's probe interval: on the A4 loop the
            # chargers are on the ring, so a fleet running without the dock
            # action passes through one every few commands
            self.node.get_logger().warn(
                f'[{self.name}] no dock action server; completing on the '
                'Nav2 result alone',
                throttle_duration_sec=self.bridge.DOCK_PROBE_INTERVAL)
            self.dock_phase = None
            return False

        if not self._dock_target_is_clear():
            self.dock_phase = None
            return False

        if self.dock_override_schedule:
            # The cube's built-in motion follows a path RMF did not plan.
            # Publishing it keeps a peer from planning through the dock pose
            # while the robot settles onto it, at the cost of one replan per
            # dock - hence the config switch.
            data = self.bridge.get_data()
            path = [list(self.destination.position)]
            if data is not None:
                path.insert(0, list(data.position))
            self.dock_stubbornness = self.execution.override_schedule(
                self.destination.map, path, self.dock_hold)

        self.dock_phase = DOCK_PHASE_DOCKING
        self.node.get_logger().info(
            f'[{self.name}] approach done; docking at '
            f'{self.destination.position}')
        self.attempt_cmd_until_success(
            cmd=self.bridge.dock,
            args=(self.cmd_id, self.destination.position))
        return True

    def _dock_target_is_clear(self):
        """
        Check that no peer robot is standing on the dock pose.

        The cube's built-in target motion drives straight to a Position ID
        and cannot see the costmaps that keep Nav2 off other robots, so it
        would push into anything parked on the target. Nav2 has already
        brought the robot to the waypoint by this point, and a peer close
        enough to matter means the approach stopped short of it.
        """
        if self.peer_positions is None:
            return True
        target = self.destination.position
        for position in self.peer_positions():
            if position is None:
                # A robot whose pose is unknown could be anywhere, including
                # on the dock pose
                self.node.get_logger().warn(
                    f'[{self.name}] not docking: a peer position is unknown')
                return False
            distance = math.hypot(
                position[0] - target[0], position[1] - target[1])
            if distance < self.dock_peer_clearance:
                self.node.get_logger().warn(
                    f'[{self.name}] not docking: a peer is {distance:.3f} m '
                    f'from the dock pose; completing on the Nav2 result alone')
                return False
        return True

    def _release_dock_stubbornness(self):
        handle = self.dock_stubbornness
        self.dock_stubbornness = None
        if handle is not None:
            handle.release()

    def _finish_execution(self):
        self._release_dock_stubbornness()
        self.dock_phase = None
        execution = self.execution
        self.execution = None
        self.destination = None
        execution.finished()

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
