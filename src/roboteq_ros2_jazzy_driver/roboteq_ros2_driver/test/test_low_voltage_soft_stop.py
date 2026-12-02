"""Verify low-voltage soft stop and ramped recovery against a PTY controller."""
import json
import os
from pathlib import Path
import pty
import re
import select
import signal
import subprocess
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from roboteq_ros2_driver.msg import RoboteqDiagnostics


def main():
    assert os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0', '53'), 'Use an isolated domain'
    package = Path(__file__).resolve().parents[1]
    executable = subprocess.check_output(
        ['ros2', 'pkg', 'prefix', 'roboteq_ros2_driver'], text=True).strip()
    master, slave = pty.openpty()
    tty.setraw(slave)
    state = {'voltage': 13.2, 'fault': 0, 'ex': False, 'running': True}
    commands = []

    def serial_peer():
        pending = b''
        stream = set()
        while state['running']:
            if select.select([master], [], [], .01)[0]:
                pending += os.read(master, 65536)
                while b'\r' in pending:
                    raw, pending = pending.split(b'\r', 1)
                    command = raw.decode(errors='ignore').strip()
                    commands.append((time.monotonic(), command))
                    if command.startswith('# C_'):
                        stream = set(re.findall(r'\?([A-Z]+)', command))
                    elif command.startswith('?'):
                        stream.clear()
                    if command.startswith('!EX'):
                        state['ex'] = True
                    elif command == '!MG':
                        state['ex'] = False
            voltage = round(state['voltage'] * 10)
            fault = state['fault'] | (16 if state['ex'] else 0)
            replies = {'V': f'138:{voltage}:5000', 'FF': str(fault),
                       'CB': '0:0', 'A': '0:0', 'BS': '0:0',
                       'FS': '9', 'FM': '3:128', 'P': '123:-234'}
            packet = ''.join(f'{key}={value}\r' for key, value in replies.items() if key in stream)
            if packet:
                os.write(master, packet.encode())

    thread = threading.Thread(target=serial_peer, daemon=True)
    thread.start()
    log = Path('/tmp/sirius-low-voltage-soft-stop.log').open('w')
    process = subprocess.Popen([
        executable + '/lib/roboteq_ros2_driver/roboteq_ros2_driver_node', '--ros-args',
        '--params-file', str(package / 'config/roboteq.yaml'),
        '-p', 'port:=' + os.ttyname(slave),
        '-p', 'pub_odom_tf:=false',
        '-p', 'estop_start_active:=false',
        '-p', 'estop_latch_hardware:=false',
        '-p', 'estop_debounce_count:=5',
        '-p', 'low_voltage_confirm_time:=0.30',
        '-p', 'low_voltage_stop_decel:=0.80',
        '-p', 'low_voltage_hard_voltage:=9.0',
        '-p', 'estop_recovery_hold:=0.50',
        '-p', 'estop_resume_accel:=0.60',
        '-p', 'publish_status:=true'], stdout=log, stderr=log)
    rclpy.init()
    node = rclpy.create_node('low_voltage_soft_stop_test')
    velocity = node.create_publisher(Twist, '/cmd_vel', 10)
    diagnostics = []
    node.create_subscription(RoboteqDiagnostics, '/roboteq/diagnostics', diagnostics.append, 100)
    command = Twist()
    command.linear.x = .6

    def run(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            velocity.publish(command)
            rclpy.spin_once(node, timeout_sec=.02)
            assert process.poll() is None, 'driver exited'

    def last():
        assert diagnostics, 'no diagnostics received'
        return diagnostics[-1]

    def nonzero(since):
        return [c for t, c in commands if t >= since and re.match(r'!G [12] -?[1-9][0-9]*$', c)]

    try:
        started = time.monotonic()
        run(2)
        assert velocity.get_subscription_count(), 'driver not discovered'
        assert nonzero(started), 'normal driving must produce motor commands'
        assert abs(last().target_speed_right - .6) < 1e-5
        assert not last().low_voltage_stop_active and not last().low_voltage_estop

        # A short dip below the trip threshold must be ignored (no lurch/stop).
        state['voltage'] = 10.3
        run(.15)
        state['voltage'] = 13.2
        run(.50)
        assert not last().low_voltage_stop_active and not last().low_voltage_estop
        assert abs(last().target_speed_right - .6) < 1e-5

        # Voltage just below the trip threshold must start a soft stop, not a hard cut.
        state['voltage'] = 10.3
        soft_started = time.monotonic()
        run(.40)
        soft = last()
        assert soft.low_voltage_stop_active, 'low voltage must start a soft stop'
        assert soft.limited_target_speed_right < .6, 'target must ramp down'
        assert soft.limited_target_speed_right > 0.0, 'target must not jump to zero'
        assert nonzero(soft_started), 'motor commands must remain nonzero during ramp'

        # The ramp must finish, then motor output must be cut.
        run(1.0)
        stopped = last()
        assert stopped.low_voltage_estop and stopped.hardware_estop and stopped.estop_active
        assert not stopped.low_voltage_stop_active
        assert abs(stopped.limited_target_speed_right) < 1e-6
        assert not nonzero(time.monotonic() - .1), 'motor output must be zero after ramp'

        # Recovery must wait for the hold time.
        state['voltage'] = 13.2
        run(.30)
        assert last().estop_active, 'must not restart before recovery hold'
        assert not nonzero(time.monotonic() - .1)

        # After the hold, resume must ramp from zero instead of jumping to the command.
        run(.35)
        resumed = last()
        assert not resumed.estop_active and not resumed.hardware_estop
        assert resumed.low_voltage_stop_active is False
        assert 0.0 < resumed.limited_target_speed_right < .6, 'resume must ramp up'
        assert nonzero(time.monotonic() - .1), 'resume must produce motor commands'

        # The ramp must eventually reach the commanded speed.
        run(1.2)
        assert abs(last().limited_target_speed_right - .6) < 1e-3
        print(json.dumps({'soft_stop_ramp': True, 'hard_cut_after_ramp': True,
                          'recovery_hold': True, 'resume_ramp': True,
                          'log': '/tmp/sirius-low-voltage-soft-stop.log'}))
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.kill(); process.wait()
        state['running'] = False
        thread.join(timeout=1)
        log.close(); os.close(master); os.close(slave)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
