#!/usr/bin/env python3
"""Capture a single Sirius cold start over USB serial, without ROS.

Monitor mode only issues read queries. --pulse is for the secured, lifted NUC
robot whose direction profile maps a negative command to forward on both motors.
--replay uses a bounded CSV of previously observed command pairs.
Logs retain raw bytes as hex and decoded, timestamped lines for offline analysis.
"""
import argparse
import csv
import fcntl
import json
import re
import signal
import socket
import subprocess
import termios
import time
from datetime import datetime
from pathlib import Path

import serial

DEVICE = Path("/dev/serial/by-id/usb-Roboteq_Motor_Controller_SBL2XXX-if00")
CORE = ("CB", "BS", "P", "A", "BA", "V", "FF", "FS", "FM")
EXTRA = (
    "?M", "?C", "?S", "?T", "?HS 1", "?HS 2", "?SEC 1", "?SEC 2",
)
CONFIG = (
    "?FID", "?TRN", "~RWD", "~ECHOF", "~CPRI 1", "~CPRI 2", "~CPRI 3",
    *(f"~{key} {ch}" for key in ("MMOD", "ALIM", "MXRPM", "MAC", "MDEC",
                               "BPOL", "BLFB", "EMOD", "EPPR", "ENCP", "KP", "KI", "KD")
      for ch in (1, 2)),
)
STOP = "!G 1 0\r!G 2 0"
MAX_CURRENT_A = 8.0
FRESH_SECONDS = 0.25


class Capture:
    def __init__(self, port, raw_file, lines_file):
        self.port = port
        self.raw_file = raw_file
        self.lines = csv.writer(lines_file)
        self.lines.writerow(("wall_ns", "elapsed_s", "phase", "direction", "line"))
        self.start = time.monotonic()
        self.phase = "setup"
        self.latest = {}
        self.pending = b""

    def event(self, direction, data):
        wall_ns, mono = time.time_ns(), time.monotonic()
        elapsed = mono - self.start
        self.raw_file.write(json.dumps({"wall_ns": wall_ns, "elapsed_s": elapsed,
                                       "phase": self.phase, "direction": direction,
                                       "hex": data.hex()}) + "\n")
        return wall_ns, mono, elapsed

    def send(self, command):
        data = (command + "\r").encode("ascii")
        self.port.write(data)
        wall, _, elapsed = self.event("tx", data)
        self.lines.writerow((wall, elapsed, self.phase, "tx", command.replace("\r", " | ")))

    def read(self):
        chunk = self.port.read(min(self.port.in_waiting or 1, 4096))
        if not chunk:
            return []
        wall, mono, elapsed = self.event("rx", chunk)
        fragments = re.split(b"[\r\n]", self.pending + chunk)
        self.pending = fragments.pop()
        decoded = []
        for fragment in fragments:
            line = fragment.decode("ascii", "replace").strip()
            if not line:
                continue
            self.lines.writerow((wall, elapsed, self.phase, "rx", line))
            decoded.append(line)
            key, sep, fields = line.partition("=")
            if sep:
                try:
                    values = [int(value) for value in fields.split(":")]
                except ValueError:
                    continue
                self.latest[key] = (mono, values)
        return decoded

    def query(self, command):
        key = command[1:].split()[0]
        self.send(command)
        deadline = time.monotonic() + 0.18
        while time.monotonic() < deadline:
            for line in self.read():
                if line.startswith(key + "="):
                    return line
                if line == "-":
                    return line
        return None

    def stream(self, queries):
        self.send("# C_" + "_".join(queries) + "_# 3")
        self.latest.clear()

    def check_feedback(self, start=False):
        for key, count in (("V", 2), ("A", 2), ("FF", 1), ("P", 2), ("BS", 2), ("CB", 2), ("FM", 2)):
            if key not in self.latest:
                raise RuntimeError(f"{key} missing")
            stamp, values = self.latest[key]
            if len(values) < count or time.monotonic() - stamp > FRESH_SECONDS:
                raise RuntimeError(f"{key} stale/incomplete")
        if self.latest["V"][1][1] < (120 if start else 105):
            raise RuntimeError(f"Main voltage low: {self.latest['V'][1]}")
        if any(self.latest["FF"][1]):
            raise RuntimeError(f"Roboteq fault: {self.latest['FF'][1]}")
        if max(map(abs, self.latest["A"][1])) > MAX_CURRENT_A * 10:
            raise RuntimeError(f"Motor current exceeded {MAX_CURRENT_A:g} A: {self.latest['A'][1]}")
        if start and (any(self.latest["P"][1]) or any(self.latest["BS"][1])):
            raise RuntimeError("Prior to start, motor output and RPM must both be zero")

    def capture_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.read()

    def pulse(self):
        self.phase = "pulse"
        start = time.monotonic()
        next_command = start
        while time.monotonic() - start < 2.0:
            self.read()
            self.check_feedback()
            now = time.monotonic()
            if now - start >= 2.0:
                break
            if now >= next_command:
                ramp = min(1.0, (now - start + 0.04) / 0.35)
                self.send(f"!G 1 {-round(110 * ramp)}\r!G 2 {-round(85 * ramp)}")
                next_command = now + 0.04

    def replay(self, samples):
        self.phase = "replay"
        start = time.monotonic()
        read_timeout = self.port.timeout
        self.port.timeout = 0.001
        try:
            for elapsed, ch1, ch2 in samples:
                deadline = start + elapsed
                while time.monotonic() < deadline:
                    self.read()
                    self.check_feedback()
                if time.monotonic() - deadline > 0.025:
                    raise RuntimeError("The serial replay missed its command deadline")
                self.send(f"!G 1 {ch1}\r!G 2 {ch2}")
        finally:
            self.port.timeout = read_timeout


def load_replay(path):
    with path.open(newline="") as infile:
        samples = [(float(row["elapsed_s"]), int(row["ch1"]), int(row["ch2"]))
                   for row in csv.DictReader(infile)]
    if len(samples) < 2 or samples[0][0] != 0.0 or samples[-1][1:] != (0, 0):
        raise ValueError("Replay must start at t=0 and finish with zero on both channels")
    if samples[-1][0] > 3.0 or any(max(abs(ch1), abs(ch2)) > 120 for _, ch1, ch2 in samples):
        raise ValueError("Replay exceeds three seconds or 120 command units")
    if not all(0.0 < b[0] - a[0] <= 0.10 for a, b in zip(samples, samples[1:])):
        raise ValueError("Replay timestamps must increase with gaps of at most 100 ms")
    return samples


def require_pulse_config(config):
    # The original Roboteq protection stays enabled. RWD bounds motion if the
    # process or serial connection dies before we can send the zero command.
    def number(command):
        result = config[command] or ""
        _, sep, value = result.partition("=")
        if not sep:
            raise RuntimeError(f"Unverified motor configuration: {command}")
        return int(value)

    if not 0 < number("~RWD") <= 1000:
        raise RuntimeError("Roboteq serial watchdog must be enabled and at most 1000 ms")
    for ch in (1, 2):
        if number(f"~MMOD {ch}") != 0:
            raise RuntimeError(f"CH{ch} is not open loop")
        if not 0 < number(f"~ALIM {ch}") <= 120:
            raise RuntimeError(f"CH{ch} current limit exceeds the Sirius driver limit")


def interrupt(signum, _frame):
    raise InterruptedError(f"Signal {signum}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New directory for logs")
    motion = parser.add_mutually_exclusive_group()
    motion.add_argument("--pulse", action="store_true", help="One two-second pulse on the secured lifted robot")
    motion.add_argument("--replay", type=Path, help="Replay elapsed_s,ch1,ch2 on the secured lifted robot")
    parser.add_argument("--wait-for-observer", action="store_true", help="Wait for a go file in the output directory")
    args = parser.parse_args()
    samples = load_replay(args.replay) if args.replay else None
    if args.wait_for_observer and not (args.pulse or samples):
        parser.error("--wait-for-observer requires --pulse or --replay")
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)

    device = DEVICE.resolve(strict=True)
    users = subprocess.run(["fuser", str(device)], capture_output=True, check=False)
    if users.returncode != 1:
        raise RuntimeError(f"Cannot establish exclusive port ownership: {users.stdout!r} {users.stderr!r}")

    args.output.mkdir(parents=True, exist_ok=False)
    info_file = args.output / "run.json"
    info = {"device": str(device), "host": socket.gethostname(), "baud": 230400,
            "started_at": datetime.now().astimezone().isoformat(), "pulse_requested": args.pulse,
            "replay_file": str(args.replay) if args.replay else None,
            "replay_samples": len(samples) if samples else 0,
            "pulse_sent": False, "stop_written": False, "outcome": "incomplete"}
    try:
        with (
            serial.Serial(str(DEVICE), 230400, timeout=0.006, write_timeout=0.05, exclusive=True) as port,
            (args.output / "serial.jsonl").open("w", buffering=1) as raw,
            (args.output / "lines.csv").open("w", buffering=1) as lines,
        ):
            fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
            capture = Capture(port, raw, lines)
            try:
                capture.send("#")
                capture.capture_for(0.15)
                config = {command: capture.query(command) for command in CONFIG}
                info["configuration"] = config
                supported = [command for command in EXTRA if capture.query(command) not in (None, "-")]
                schedule = ["?" + key for key in CORE] + supported
                info["stream"] = schedule
                capture.phase = "baseline"
                capture.stream(schedule)
                capture.capture_for(1.0)
                if args.pulse or samples:
                    require_pulse_config(config)
                    capture.check_feedback(start=True)
                    if args.wait_for_observer:
                        (args.output / "ready").touch()
                        print("静止確認済み・目視の合図を待機中", flush=True)
                        deadline = time.monotonic() + 180.0
                        while not (args.output / "go").is_file():
                            if time.monotonic() >= deadline:
                                raise TimeoutError("No go file received")
                            capture.read()
                            capture.check_feedback(start=True)
                        capture.check_feedback(start=True)
                    try:
                        info["pulse_sent"] = True
                        print("両輪の初動を記録中", flush=True)
                        if samples:
                            capture.replay(samples)
                        else:
                            capture.pulse()
                    finally:
                        capture.phase = "stop"
                        capture.send(STOP)
                        info["stop_written"] = True
                        capture.capture_for(0.075)
                        capture.send(STOP)
                        capture.phase = "after_stop"
                        capture.capture_for(1.5)
                        capture.check_feedback(start=True)
                        info["stop_confirmed"] = True
                else:
                    capture.capture_for(2.0)
                info["outcome"] = "complete"
            finally:
                capture.send("#")
                fcntl.ioctl(port.fileno(), termios.TIOCNXCL)
    except (Exception, KeyboardInterrupt) as error:
        info["outcome"] = str(error) or type(error).__name__
        raise
    finally:
        info_file.write_text(json.dumps(info, indent=2, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
