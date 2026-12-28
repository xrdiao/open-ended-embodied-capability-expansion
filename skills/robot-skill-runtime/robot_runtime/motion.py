"""Public-feedback safety for local streaming motion. No control policy."""
from dataclasses import dataclass
from math import isfinite
import threading
import time

from .cap_types import Result


@dataclass(frozen=True)
class MotionSafety:
    """Callbacks must be bounded and thread-safe; snapshot is read-only."""

    snapshot: object
    stop: object
    verify_arrival: object
    max_tilt_deg: float


class MotionGuard:
    def __init__(self, safety, goal, timeout_s, on_trip):
        self.safety, self.goal = safety, goal
        self.deadline = time.monotonic() + timeout_s
        self.on_trip = on_trip
        self.lock = threading.RLock()
        self.done = threading.Event()
        self.result = None
        self.thread = threading.Thread(target=self.watch, daemon=True)
        self.last_stamp = None
        self.last_update = time.monotonic()

    def check(self):
        with self.lock:
            if self.result is not None:
                return self.result
            now = time.monotonic()
            if now >= self.deadline:
                return self.finish('timeout', 'motion deadline reached')
            try:
                obs = self.safety.snapshot()
                tilt = obs['tilt_deg']
                stamp = obs['stamp_ns']
                if (obs.get('fresh') is not True or obs.get('health', 'ok') != 'ok'
                        or obs.get('epoch') != self.goal['epoch'] or type(stamp) is not int
                        or self.last_stamp is not None and stamp < self.last_stamp
                        or obs.get('unexpected_contact') is not False
                        or not isfinite(tilt) or abs(tilt) >= self.safety.max_tilt_deg):
                    return self.finish('protected', 'motion feedback, tilt or contact guard')
                if self.last_stamp != stamp:
                    self.last_stamp, self.last_update = stamp, now
                if now - self.last_update >= .25:
                    return self.finish('protected', 'motion feedback source stamp stalled')
            except Exception as exc:
                return self.finish('protected', f'public safety observation failed: {exc}')
            return None

    def watch(self):
        while not self.done.wait(.02):
            result = self.check()
            if result is not None:
                self.on_trip(result)
                return

    def finish(self, outcome, reason=''):
        with self.lock:
            if self.result is not None:
                return self.result
            self.done.set()
            arrived = False
            if outcome == 'arrived_stable':
                try:
                    arrived = self.safety.verify_arrival(self.goal, self.safety.snapshot()) is True
                except Exception:
                    arrived = False
            stopped = stable = False
            try:
                stop = self.safety.stop()
                stopped = stop.get('control_disabled') is True and stop.get('zero_effort_confirmed') is True
                stable = (stopped and stop.get('physical_stability_confirmed') is True
                          and type(stop.get('stamp_ns')) is int and self.last_stamp is not None
                          and stop['stamp_ns'] > self.last_stamp)
            except Exception as exc:
                reason += f'; stop callback failed: {exc}'
            if outcome == 'arrived_stable' and not (arrived and stable):
                outcome, reason = 'protected', 'arrival or physical stop stability unconfirmed'
            value = dict(outcome=outcome, control_disabled_and_zero=stopped,
                         physical_stability_confirmed=stable)
            status = 'effective' if outcome == 'arrived_stable' else 'timeout' if outcome == 'timeout' else 'degraded'
            self.result = Result(status, value, reason)
            return self.result
