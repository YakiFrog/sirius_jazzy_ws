"""Send an explicit route-control command to mv_goal in the selected domain."""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time


COMMANDS = ('pause', 'resume')
ROUTE_COMMANDS = {'route_state': 'state', 'route_pause': 'pause', 'route_resume': 'resume', 'goto': 'goto'}


def send_navigation_control(command, domain):
    if command not in COMMANDS:
        raise ValueError('一時停止または再開を指定してください')
    try:
        result = subprocess.run(
            ['bash', '-c', 'source /opt/ros/jazzy/setup.bash && exec /usr/bin/python3 "$@"',
             'navigation-control', str(Path(__file__).resolve()), command],
            env={**os.environ, 'ROS_DOMAIN_ID': str(domain)}, capture_output=True,
            text=True, timeout=8, check=False,
        )
    except subprocess.TimeoutExpired:
        return {'ok': False, 'error': '指令の配信結果を確認できませんでした'}, 504
    except OSError:
        return {'ok': False, 'error': 'ROSの指令送信を起動できませんでした'}, 503
    if result.returncode == 0:
        return {'ok': True, 'command': command}, 200
    if result.returncode == 2:
        return {'ok': False, 'error': 'このROSドメインでmv_goalが見つかりません'}, 409
    return {'ok': False, 'error': 'ROSに指令を送信できませんでした'}, 503


def publish(command):
    import rclpy
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node('sirius_launcher_navigation_control')
    try:
        topic = '/nav_control'
        publisher = node.create_publisher(String, topic, 10)
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            readers = node.get_subscriptions_info_by_topic(topic)
            if publisher.get_subscription_count() and any(
                reader.node_name == 'nav2_goal_client' and reader.topic_type == 'std_msgs/msg/String'
                for reader in readers
            ):
                publisher.publish(String(data=command))
                # Keep the one-shot writer alive while the middleware transmits.
                rclpy.spin_once(node, timeout_sec=0.5)
                return 0
            rclpy.spin_once(node, timeout_sec=0.1)
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


def send_waypoint_control(command, domain, route_id=None, index=None):
    if not isinstance(command, str) or command not in ROUTE_COMMANDS:
        raise ValueError('未対応の走行指令です')
    if command == 'goto':
        if not isinstance(route_id, str) or not re.fullmatch(r'[a-f0-9]{32}', route_id):
            raise ValueError('現在のルートでウェイポイントを選び直してください')
        if type(index) is not int or not 1 <= index <= 2**31 - 1:
            raise ValueError('現在のルートからウェイポイントを指定してください')
    else:
        route_id, index = '', 0
    script = Path(__file__).resolve()
    setup = script.parents[2] / 'install/setup.bash'
    try:
        result = subprocess.run(
            ['bash', '-c', 'source "$1" >/dev/null && shift && exec /usr/bin/python3 "$@"',
             'waypoint-control', str(setup), str(script), 'route', ROUTE_COMMANDS[command], route_id, str(index)],
            env={**os.environ, 'ROS_DOMAIN_ID': str(domain)}, capture_output=True,
            text=True, timeout=12, check=False,
        )
    except subprocess.TimeoutExpired:
        return {'ok': False, 'error': 'mv_goalからの応答を確認できませんでした'}, 504
    except OSError:
        return {'ok': False, 'error': 'ROSの指令送信を起動できませんでした'}, 503
    if result.returncode != 0:
        errors = {
            2: ('このROSドメインで操作対応版のmv_goalが見つかりません', 409),
            3: ('複数のmv_goalが稼働しています。対象を1つにしてください', 409),
            4: ('mv_goalからの応答を確認できませんでした', 504),
        }
        error, status = errors.get(result.returncode, ('ROSに接続できませんでした', 503))
        return {'ok': False, 'error': error}, status
    try:
        data = json.loads(result.stdout)
    except ValueError:
        return {'ok': False, 'error': 'mv_goalの応答を読み取れませんでした'}, 503
    return data, 200 if data['ok'] else 409


def call_waypoint_control(command, route_id, index):
    import rclpy
    from sirius_interfaces.srv import WaypointRouteControl

    rclpy.init(args=[])
    node = rclpy.create_node('sirius_launcher_waypoint_control')
    try:
        client = node.create_client(WaypointRouteControl, '/nav2_goal_client/route_control')
        if not client.wait_for_service(timeout_sec=3.0):
            return 2
        if node.get_node_names_and_namespaces().count(('nav2_goal_client', '/')) > 1:
            return 3
        request = WaypointRouteControl.Request(command=command, route_id=route_id, index=index)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
        if not future.done():
            return 4
        response = future.result()
        print(json.dumps({
            'ok': response.ok,
            'error': response.message,
            'phase': response.phase,
            'route_id': response.route_id,
            'route': response.route,
            'current_index': response.current_index,
            'waypoint_numbers': list(response.waypoint_numbers),
            'can_go_to': response.can_go_to,
        }))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    if len(sys.argv) == 5 and sys.argv[1] == 'route' and sys.argv[2] in ROUTE_COMMANDS.values():
        raise SystemExit(call_waypoint_control(sys.argv[2], sys.argv[3], int(sys.argv[4])))
    if len(sys.argv) != 2 or sys.argv[1] not in COMMANDS:
        raise SystemExit(1)
    raise SystemExit(publish(sys.argv[1]))
