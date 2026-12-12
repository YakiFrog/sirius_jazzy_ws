import json
import signal
import sys
import time
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.convert import message_to_ordereddict
from roboteq_ros2_driver.msg import RoboteqDiagnostics, RoboteqStatus

run = Path(sys.argv[1])
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
node = rclpy.create_node("sirius_raised_wheel_test")
publisher = node.create_publisher(Twist, "/cmd_vel", 10)
latest = {}
record = (run / "telemetry.jsonl").open("w", buffering=1)


def received(key, msg):
    received_at = time.monotonic()
    latest[key] = (received_at, msg)
    if key == "diag" and msg.md_output_valid_ch1 and msg.md_output_valid_ch2:
        latest["motor_output"] = (received_at, msg)
    record.write(json.dumps({"topic": key, "wall_ns": time.time_ns(),
                             "msg": message_to_ordereddict(msg)}) + "\n")


node.create_subscription(RoboteqStatus, "/roboteq/status", lambda m: received("status", m), 10)
node.create_subscription(RoboteqDiagnostics, "/roboteq/diagnostics", lambda m: received("diag", m), 10)


def signal_handler(signum, _frame):
    raise InterruptedError(f"Interrupted {signum}")


for signum in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
    signal.signal(signum, signal_handler)


def check(*, still=False):
    for key in ("status", "diag"):
        assert key in latest and time.monotonic() - latest[key][0] < 0.26, f"{key} missing or stale"
    s, d = latest["status"][1], latest["diag"][1]
    assert s.fault_flags == 0 and not d.estop_active, f"Fault {s.fault_flags} or E-stop"
    assert s.voltage >= (12.0 if still else 10.5), f"Main voltage {s.voltage}"
    assert max(abs(s.current_ch1), abs(s.current_ch2)) <= 8.0, "Current crossed 8 A"
    seen, output = latest.get("motor_output", (0.0, d))
    assert d.closed_loop and time.monotonic()-seen < .18, (
        f"Missing motor output feedback: closed_loop={d.closed_loop} "
        f"valid={d.md_output_valid_ch1}/{d.md_output_valid_ch2} "
        f"age={d.md_output_age_ch1}/{d.md_output_age_ch2}"
    )
    assert max(abs(output.md_output_ch1), abs(output.md_output_ch2)) <= 200, "Motor output crossed 200"
    if still:
        assert (s.rpm_ch1, s.rpm_ch2, output.md_output_ch1, output.md_output_ch2) == (0, 0, 0, 0), "Motors not idle"
        assert node.count_publishers("/cmd_vel") == 1, "Unexpected second cmd_vel publisher"
        subscribers = {n.node_name for n in node.get_subscriptions_info_by_topic("/cmd_vel")}
        assert {"roboteq_ros2_driver", "rosbag2_recorder"} <= subscribers, f"Missing driver/recorder {subscribers}"


def mark(name):
    value = datetime.now().astimezone().isoformat()
    (run / name).write_text(value + "\n")
    print(name, value, flush=True)


attempt = False
try:
    timeout = time.monotonic() + 12.0
    while True:
        rclpy.spin_once(node, timeout_sec=0.02)
        try:
            check(still=True)
            break
        except AssertionError:
            if time.monotonic() > timeout:
                raise
    mark("ready")
    timeout = time.monotonic() + 180.0
    while not (run / "go").exists():
        if time.monotonic() >= timeout:
            raise TimeoutError("Observer did not start this run")
        rclpy.spin_once(node, timeout_sec=0.03)
    check(still=True)
    attempt = True
    mark("pulse_started")
    start = time.monotonic()
    message = Twist()
    message.linear.x = 0.10
    while time.monotonic() - start < 2.0:
        check()
        publisher.publish(message)
        record.write(json.dumps({"topic": "cmd_vel", "wall_ns": time.time_ns(), "linear_x": 0.10}) + "\n")
        rclpy.spin_once(node, timeout_sec=0.025)
        time.sleep(0.02)
finally:
    if attempt:
        publisher.publish(Twist())
        record.write(json.dumps({"topic": "cmd_vel", "wall_ns": time.time_ns(), "linear_x": 0.0}) + "\n")
        mark("zero_sent")
        until = time.monotonic() + 1.2
        while time.monotonic() < until:
            publisher.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.025)
            time.sleep(0.02)
        check(still=True)
        mark("zero_confirmed")
    record.close()
    node.destroy_node()
    rclpy.shutdown()
