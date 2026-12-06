"""One-shot Anker SOLIX DC/cigarette output command."""
import json
import os
from pathlib import Path
import shlex
import subprocess
import time


TOPIC = '/sirius/battery_dc_output'


def send_battery_dc_output(active, domain):
    script = Path(__file__).resolve()
    workspace = script.parents[2]
    command = ('source /opt/ros/jazzy/setup.bash && '
               f'source {shlex.quote(str(workspace/"install/setup.bash"))} && '
               f'exec python3 {shlex.quote(str(script))} --publish {"on" if active else "off"}')
    try:
        result = subprocess.run(
            ['bash', '-c', command], stdin=subprocess.DEVNULL,
            capture_output=True, text=True, timeout=10,
            env={**os.environ, 'ROS_DOMAIN_ID': str(domain or '0')})
    except (OSError, subprocess.TimeoutExpired) as error:
        return {'sent': False, 'error': 'シガー出力指令の送信を確認できません: ' + str(error)[:200]}
    if result.returncode:
        return {'sent': False, 'error': result.stderr.strip()[-400:] or 'シガー出力指令の送信に失敗しました'}
    return {'sent': True, 'active': active}


def wait_for_gateway(node, publisher, spin, timeout=4):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if publisher.get_subscription_count() >= 1:
            return
        spin(node, timeout_sec=.1)
    raise RuntimeError('BLEゲートウェイのシガー出力購読を確認できません')


def main():
    import argparse
    import rclpy
    from std_msgs.msg import Bool

    parser = argparse.ArgumentParser()
    parser.add_argument('--publish', choices=('on', 'off'), required=True)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('sirius_launcher_battery_dc_output')
    try:
        publisher = node.create_publisher(Bool, TOPIC, 10)
        wait_for_gateway(node, publisher, rclpy.spin_once)
        message = Bool()
        message.data = args.publish == 'on'
        publisher.publish(message)
        for _ in range(3):
            rclpy.spin_once(node, timeout_sec=.1)
        print(json.dumps({'sent': True}))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
