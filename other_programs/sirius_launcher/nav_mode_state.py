#!/usr/bin/env python3
"""Track the confirmed driving mode for the current Nav2 controller instance."""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String
from sirius_navigation.navigation_modes import (
    navigation_mode_controller,
    resolve_navigation_mode_config,
)


def write_state(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(payload, ensure_ascii=False), encoding='utf-8')
    os.replace(temporary, path)


class NavModeState(Node):
    def __init__(self, output, domain):
        super().__init__('nav_mode_state_writer')
        self.output = Path(output)
        self.domain = str(domain)
        self.pid_path = Path('/tmp') / f'sirius_nav_mode_state_{self.domain}.pid'
        self.applied_path = Path('/tmp') / f'sirius_nav_mode_applied_{self.domain}.json'
        self.last_applied_received_at = 0.0
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.subscription = self.create_subscription(
            String, '/sirius/navigation_mode', self.on_mode, qos)
        selector_qos = QoSProfile(depth=1)
        selector_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        selector_qos.reliability = ReliabilityPolicy.RELIABLE
        self.controller_selector_pub = self.create_publisher(
            String, '/controller_selector', selector_qos)
        try:
            previous = json.loads(self.output.read_text(encoding='utf-8'))
            self.previous = previous if isinstance(previous, dict) else {}
        except (OSError, ValueError):
            self.previous = {}
        self.controller_gid = None
        self.mode = None
        self.probe = None
        normal = resolve_navigation_mode_config('normal')
        self.normal_values = {
            '/controller_server': {
                key: normal['/controller_server'][key]
                for key in ('FollowPath.vx_max', 'FollowPath.wz_max',
                            'FollowPath.PathAlignCritic.cost_weight')
            },
            '/bt_navigator': normal['/bt_navigator'],
        }
        self.parameter_clients = {
            name: self.create_client(GetParameters, name + '/get_parameters')
            for name in self.normal_values
        }
        self.timer = self.create_timer(1.0, self.poll)
        self.pid_path.write_text(str(os.getpid()))
        self.poll()

    def report(self, mode=None, source='ros'):
        self.mode = mode
        if mode:
            try:
                selector = navigation_mode_controller(mode)
            except ValueError:
                selector = None
            if selector:
                self.controller_selector_pub.publish(String(data=selector))
        write_state(self.output, {
            'status': 'ok' if mode else 'waiting',
            'mode': mode,
            'domain': self.domain,
            'received_at': time.time(),
            'pid': os.getpid(),
            'source': source,
            'controller_gid': self.controller_gid,
        })

    def check_controller(self):
        endpoints = self.get_publishers_info_by_topic('/follow_path/_action/status')
        gids = {bytes(endpoint.endpoint_gid).hex() for endpoint in endpoints
                if endpoint.node_name == 'controller_server'}
        gid = next(iter(gids)) if len(gids) == 1 else ''
        if gid != self.controller_gid:
            self.controller_gid = gid
            self.probe = None
            previous = self.previous
            if gid:
                self.previous = {}
            if gid and previous.get('controller_gid') == gid and previous.get('status') == 'ok':
                self.report(previous.get('mode'), previous.get('source', 'ros'))
            else:
                self.report()
        return bool(gid)

    def poll_applied(self):
        """Pick up the shell/launcher apply result even if a mode message is missed."""
        try:
            data = json.loads(self.applied_path.read_text(encoding='utf-8'))
        except (OSError, ValueError):
            return
        if not isinstance(data, dict) or data.get('status') != 'ok':
            return
        mode = str(data.get('mode') or '').strip()
        received_at = float(data.get('received_at') or 0.0)
        if mode and received_at > self.last_applied_received_at:
            self.last_applied_received_at = received_at
            self.report(mode, source='apply')

    def poll(self):
        self.poll_applied()
        if not self.check_controller() or self.mode:
            return
        if self.probe is None:
            if not all(client.service_is_ready() for client in self.parameter_clients.values()):
                return
            futures = {}
            for name, client in self.parameter_clients.items():
                request = GetParameters.Request(names=list(self.normal_values[name]))
                futures[name] = client.call_async(request)
            self.probe = (time.monotonic(), futures)
            return
        started, futures = self.probe
        if not all(future.done() for future in futures.values()):
            if time.monotonic() - started > 3:
                for future in futures.values():
                    future.cancel()
                self.probe = None
            return
        self.probe = None
        try:
            for name, future in futures.items():
                expected = list(self.normal_values[name].values())
                values = future.result().values
                actual = [
                    value.string_value if value.type == ParameterType.PARAMETER_STRING else
                    value.double_value if value.type == ParameterType.PARAMETER_DOUBLE else None
                    for value in values
                ]
                if actual != expected:
                    return
        except Exception as error:
            self.get_logger().debug(f'Nav2 parameter read failed: {error}')
            return
        self.report('normal', source='startup_parameters')

    def on_mode(self, message):
        mode = str(message.data or '').strip()
        # A mode notification is authoritative. Do not drop it just because the
        # action server is briefly unavailable during a controller/BT switch.
        if mode:
            self.report(mode)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--domain', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = NavModeState(args.output, args.domain)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            if node.pid_path.read_text().strip() == str(os.getpid()):
                node.pid_path.unlink()
        except (OSError, ValueError):
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
