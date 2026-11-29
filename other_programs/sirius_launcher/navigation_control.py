"""Send an explicit route-control command to mv_goal in the selected domain."""
import os
from pathlib import Path
import subprocess
import sys
import time


COMMANDS = ('pause', 'resume')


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


if __name__ == '__main__':
    if len(sys.argv) != 2 or sys.argv[1] not in COMMANDS:
        raise SystemExit(1)
    raise SystemExit(publish(sys.argv[1]))
