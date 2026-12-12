"""Serialize automatic navigation announcements to the interrupting Face API."""
from dataclasses import dataclass
import logging
import threading
import time


FAULTS = frozenset(('planner_fault', 'navigation_fault'))
OBSTACLE_STOPS = frozenset(('mppi_blocked', 'waitpath_wait', 'mppi_please_move'))


@dataclass
class Announcement:
    key: str
    text: str
    direction: str | None
    ready_at: float
    expires_at: float
    priority: int
    voice: dict | None = None


class NavigationSpeechOutput:
    def __init__(self, send, enabled, logger=None, line_enabled=None):
        self.send = send
        self.enabled = enabled
        self.line_enabled = line_enabled or (lambda key: True)
        self.logger = logger or logging.getLogger(__name__)
        self.condition = threading.Condition()
        self.pending = {}
        self.next_at = 0.
        self.protect_fault_until = 0.
        threading.Thread(target=self.run, daemon=True, name='navigation-speech-output').start()

    def enqueue(self, key, text, direction=None, *, voice=None):
        now = time.monotonic()
        fault = key in FAULTS
        stop = key in OBSTACLE_STOPS
        with self.condition:
            if key in self.pending or (fault and (now < self.protect_fault_until
                                                   or OBSTACLE_STOPS & self.pending.keys())):
                return False
            if stop:
                for other in FAULTS:
                    self.pending.pop(other, None)
            self.pending[key] = Announcement(
                key, text, direction, now + (1.2 if fault else 0.), now + (6. if stop else 4.),
                2 if stop else 0 if fault else 1, voice)
            self.condition.notify()
        return True

    def run(self):
        while True:
            with self.condition:
                now = time.monotonic()
                self.pending = {key: item for key, item in self.pending.items() if item.expires_at > now}
                if not self.pending:
                    self.condition.wait()
                    continue
                when = max(self.next_at, min(item.ready_at for item in self.pending.values()))
                if when > now:
                    self.condition.wait(when - now)
                    continue
                item = max((item for item in self.pending.values() if item.ready_at <= now),
                           key=lambda item: (item.priority, -item.ready_at))
                del self.pending[item.key]
                if item.key in OBSTACLE_STOPS:
                    # Speak() starts an interrupting playback; suppress a
                    # related generic error while this utterance is playing.
                    self.protect_fault_until = now + 6.
            if not self.enabled() or not self.line_enabled(item.key):
                continue
            try:
                self.logger.info(f'自動読み上げ: {item.key} / {item.text}')
                if item.voice is None:
                    self.send(item.text, item.direction)
                else:
                    self.send(item.text, item.direction, item.voice)
                self.logger.info(f'Face受付: {item.key}')
            except Exception as error:
                self.logger.warning(f'走行状態の読み上げに失敗しました: {item.key} / {error}')
            # Face acknowledges receipt, not completion. Space submissions so
            # consecutive navigation events do not immediately interrupt.
            self.next_at = max(now + 3., time.monotonic() + 1., now + .15 * len(item.text) + .7)
