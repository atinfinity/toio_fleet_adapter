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
Open-RMF EasyFullControl fleet adapter for toio Core Cubes.

Based on rmf_demos_fleet_adapter, with the REST fleet-manager layer
replaced by direct per-robot Nav2 connections (see nav2_bridge).
"""

import argparse
import sys
import threading
import time

import rclpy
from rclpy.duration import Duration
import rclpy.node
from rclpy.parameter import Parameter

import rmf_adapter
from rmf_adapter import Adapter
import rmf_adapter.easy_full_control as rmf_easy

from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

import yaml

from .nav2_bridge import ToioNav2Bridge
from .robot_adapter import ActionSettings
from .robot_adapter import RobotAdapter
from .ros_connections import FleetRosInterfaces


def main(argv=sys.argv):
    rclpy.init(args=argv)
    rmf_adapter.init_rclcpp()
    args_without_ros = rclpy.utilities.remove_ros_args(argv)

    parser = argparse.ArgumentParser(
        prog='fleet_adapter',
        description='Configure and spin up the toio fleet adapter')
    parser.add_argument(
        '-c', '--config_file', type=str, required=True,
        help='Path to the config.yaml file')
    parser.add_argument(
        '-n', '--nav_graph', type=str, required=True,
        help='Path to the nav_graph for this fleet adapter')
    parser.add_argument(
        '-sim', '--use_sim_time', action='store_true',
        help='Use sim time, default: false')
    args = parser.parse_args(args_without_ros[1:])
    print('Starting toio fleet adapter...')

    fleet_config = rmf_easy.FleetConfiguration.from_config_files(
        args.config_file, args.nav_graph)
    assert fleet_config, \
        f'Failed to parse config file [{args.config_file}]'

    with open(args.config_file, 'r') as f:
        config_yaml = yaml.safe_load(f)
    toio_config = config_yaml.get('toio', {})
    robot_settings = toio_config.get('robots', {})
    update_period = 1.0 / toio_config.get(
        'robot_state_update_frequency', 10.0)
    pose_timeout = toio_config.get('pose_timeout', 5.0)
    escape_config = toio_config.get('escape', {})
    dock_config = toio_config.get('dock', {})
    retry_config = toio_config.get('navigate_retry', {})
    # Below this SoC RMF issues a ChargeBattery task as soon as the robot is
    # registered. A real cube does not charge on the mat, so it stays parked
    # on its charger and never yields in traffic negotiation
    # (toio_rmf_bringup#50); warn at registration so the operator notices.
    recharge_threshold = config_yaml.get('rmf_fleet', {}).get(
        'recharge_threshold', 0.2)
    action_settings = {
        category: ActionSettings(
            duration=float(cfg.get('duration', 3.0)),
            color=tuple(cfg.get('color', (0.0, 1.0, 0.0))),
            sound_id=int(cfg.get('sound', 6)))
        for category, cfg in toio_config.get('actions', {}).items()
    } or None

    fleet_name = fleet_config.fleet_name
    node = rclpy.node.Node(f'{fleet_name}_command_handle')

    # Adapter.make() fails while the RMF schedule node is still coming up,
    # which is a normal startup race in a single-launch bringup: keep
    # retrying instead of dying
    adapter = Adapter.make(f'{fleet_name}_fleet_adapter')
    while adapter is None and rclpy.ok():
        print('Waiting for the RMF schedule node before retrying...')
        time.sleep(2.0)
        adapter = Adapter.make(f'{fleet_name}_fleet_adapter')
    assert adapter, (
        'Unable to initialize fleet adapter. '
        'Please ensure RMF Schedule Node is running')

    use_sim_time = args.use_sim_time or (
        node.get_parameter('use_sim_time').get_parameter_value().bool_value)
    if use_sim_time:
        param = Parameter('use_sim_time', Parameter.Type.BOOL, True)
        node.set_parameters([param])
        adapter.node.use_sim_time()

    adapter.start()
    time.sleep(1.0)

    node.declare_parameter('server_uri', '')
    server_uri = (
        node.get_parameter('server_uri').get_parameter_value().string_value)
    if server_uri == '':
        server_uri = None
    fleet_config.server_uri = server_uri

    fleet_handle = adapter.add_easy_fleet(fleet_config)
    # Returns None on a graph RMF will not accept. A dock_name appearing on
    # more than one lane is the usual cause and is otherwise only visible as
    # an AttributeError several steps later.
    assert fleet_handle is not None, (
        'add_easy_fleet() failed; see the fleet adapter log for the reason. '
        'A duplicate dock_name in the nav graph is the usual cause - each '
        'dock name must appear on exactly one lane')

    # TF fallback for the robot positions (used in simulation, where the
    # BLE node that publishes /toio/pose is not running)
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)
    tf_listener  # Avoid unused variable warning

    robots = {}

    def peer_positions_of(name):
        """
        Positions of the other robots, None for any whose pose is stale.

        A peer that has never reported a position since startup is left
        out: it is configured but not on the mat (switched off, not
        cloned...), and RMF does not know it either. Treating it as
        'unknown' disabled dock_to_pose for every other robot whenever one
        configured cube was absent (toio_fleet_adapter#22). A peer that was
        seen and then lost still counts as unknown - it could be anywhere.
        """
        def positions():
            out = []
            for peer_name, peer in robots.items():
                if peer_name == name:
                    continue
                data = peer.bridge.get_data()
                if data is not None:
                    out.append(data.position)
                elif peer.bridge.has_ever_reported():
                    out.append(None)
            return out
        return positions

    for robot_name in fleet_config.known_robots:
        robot_config = fleet_config.get_known_robot_configuration(robot_name)
        settings = robot_settings.get(robot_name, {})
        bridge = ToioNav2Bridge(
            node,
            robot_name,
            settings.get('namespace', robot_name),
            map_name=settings.get('map', 'L1'),
            pose_timeout=pose_timeout,
            tf_buffer=tf_buffer,
            base_frame=settings.get('base_frame'),
            escape_after_failures=escape_config.get('after_failures', 2),
            escape_speed=escape_config.get('speed', 0.05),
            escape_duration=escape_config.get('duration', 2.0),
            escape_max_attempts=escape_config.get('max_attempts', 3),
            escape_bounds=escape_config.get('bounds'),
            dock_server_timeout=dock_config.get('server_timeout', 1.0),
        )
        robots[robot_name] = RobotAdapter(
            robot_name, robot_config, node, bridge, fleet_handle,
            wait_for_action_notice=toio_config.get(
                'wait_for_action_notice', False),
            action_settings=action_settings,
            dock_enabled=dock_config.get('enabled', True),
            dock_override_schedule=dock_config.get(
                'override_schedule', False),
            dock_hold=float(dock_config.get('hold', 10.0)),
            dock_peer_clearance=float(
                dock_config.get('peer_clearance', 0.05)),
            peer_positions=peer_positions_of(robot_name),
            retry_initial_delay=float(
                retry_config.get('initial_delay', 1.0)),
            retry_max_delay=float(retry_config.get('max_delay', 5.0)),
            retry_backoff=float(retry_config.get('backoff', 2.0)))
        robots[robot_name].recharge_threshold = recharge_threshold

    # Lane closure / speed limit / action notice interfaces. Held so the
    # subscriptions outlive this scope.
    fleet_ros = FleetRosInterfaces(node, fleet_handle, robots)
    fleet_ros  # Avoid unused variable warning

    def update_loop():
        while rclpy.ok():
            now = node.get_clock().now()
            for robot in robots.values():
                update_robot(robot)
            next_wakeup = now + Duration(nanoseconds=update_period * 1e9)
            while node.get_clock().now() < next_wakeup:
                time.sleep(0.001)

    update_thread = threading.Thread(target=update_loop, args=())
    update_thread.daemon = True
    update_thread.start()

    rclpy_executor = rclpy.executors.SingleThreadedExecutor()
    rclpy_executor.add_node(node)
    rclpy_executor.spin()

    node.destroy_node()
    rclpy_executor.shutdown()
    rclpy.shutdown()


def update_robot(robot: RobotAdapter):
    data = robot.bridge.get_data()
    if data is None:
        # Position unknown (e.g. BLE disconnected): skip reporting so RMF
        # does not plan with a stale position
        return

    state = rmf_easy.RobotState(data.map, data.position, data.battery_soc)

    if robot.update_handle is None:
        threshold = getattr(robot, 'recharge_threshold', None)
        if threshold is not None and data.battery_soc <= threshold:
            robot.node.get_logger().warn(
                f'[{robot.name}] registers at {data.battery_soc * 100:.0f}% '
                f'battery, at or below recharge_threshold '
                f'{threshold * 100:.0f}%: RMF will pin it to its charger with '
                f'a ChargeBattery task and it will not yield to other robots. '
                f'Charge the cube before running tasks '
                f'(toio_rmf_bringup#50)')
        robot.update_handle = robot.fleet_handle.add_robot(
            robot.name, state, robot.configuration, robot.make_callbacks())
        return

    robot.update(state)


if __name__ == '__main__':
    main(sys.argv)
