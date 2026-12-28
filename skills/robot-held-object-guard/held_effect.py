"""Independent action verification and persistent, source-timed hold checks."""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Decision:
    status: str
    reason: str
    stamp_ns: int | None


class Dwell:
    """Count only distinct, contiguous source samples."""
    def __init__(self, duration_s, max_gap_s):
        self.duration_ns = round(duration_s * 1e9)
        self.max_gap_ns = round(max_gap_s * 1e9)
        self.first = None
        self.last = None

    def update(self, stamp, valid):
        if stamp is None or not valid:
            self.first = None
            return False
        if self.last is not None and stamp <= self.last:
            if stamp < self.last:
                self.first = None
            return False
        if self.last is None or stamp - self.last > self.max_gap_ns or self.first is None:
            self.first = stamp
        self.last = stamp
        return stamp - self.first >= self.duration_ns


class HeldCondition:
    """Gate progress during a provisional lift, verified carry, or recovery.

    The caller provides independent RGB-D evidence matched to the held object.
    Scalar touch never authorizes carry on its own. Keep the same instance
    across normal actions, idle, and recovery. Clear it only after observed
    placement or confirmed separation and explicit recovery.
    """
    def __init__(self, source_plane, grip_regions, *, force_threshold=.18):
        self.phase = 'lifting'
        self.source_plane = float(source_plane)
        self.grip_regions = tuple(tuple(group) for group in grip_regions)
        self.threshold = force_threshold
        self.touch_ns = None
        self.tactile_history = deque(maxlen=120)
        self.vision_ns = None
        self.rejected_ns = None
        self.visual = None
        self.failed = False
        self.failure_stamp = None
        self.dwell = Dwell(.10, .32)
        self.qualified = None

    def touch(self, stamp, forces):
        if stamp is None:
            return False
        if self.touch_ns is not None and stamp < self.touch_ns:
            self.failed = True
            self.failure_stamp = stamp
            return False
        levels = [max((forces.get(k, 0.) for k in group), default=0.)
                  for group in self.grip_regions]
        if not levels or not all(math.isfinite(f) and f >= self.threshold for f in levels):
            return False
        if self.touch_ns != stamp:
            self.tactile_history.append(stamp)
        self.touch_ns = stamp
        return True

    def see(self, sample):
        stamp = sample['stamp_ns']
        if self.vision_ns is not None and stamp <= self.vision_ns:
            if stamp < self.vision_ns:
                self.failed = True
                self.failure_stamp = stamp
            return
        self.vision_ns = stamp
        self.visual = sample
        if not sample['associated']:
            if self.rejected_ns is None:
                self.rejected_ns = stamp
        else:
            self.rejected_ns = None
        if self.phase == 'lifting' and self.dwell.update(stamp, sample['associated'] and
                sample['bottom_lower_bound'] - self.source_plane >= .04 and
                any(abs(stamp - t) <= 45_000_000 for t in self.tactile_history)):
            self.qualified = sample.copy()

    def check(self, now_ns):
        if self.failed:
            return Decision('violated', 'Held evidence continuity was lost', self.failure_stamp)
        if self.touch_ns is None or not -30_000_000 <= now_ns - self.touch_ns <= 100_000_000:
            self.failed = True
            self.failure_stamp = self.touch_ns
            return Decision('violated', 'Opposing contact expired', self.touch_ns)
        if self.vision_ns is None or not -30_000_000 <= now_ns - self.vision_ns <= 580_000_000:
            return Decision('unknown', 'Independent held-object sample overdue', self.vision_ns)
        if self.rejected_ns is not None:
            if now_ns - self.rejected_ns >= 380_000_000:
                self.failed = True
                self.failure_stamp = self.rejected_ns
                return Decision('violated', 'Object left the observed grasp region', self.rejected_ns)
            return Decision('unknown', 'Object association is unconfirmed', self.vision_ns)
        return Decision('valid', 'Fresh touch and independently observed object', self.vision_ns)

    def promote(self, now_ns):
        if self.check(now_ns).status != 'valid' or self.qualified is None:
            return False
        self.phase = 'carrying'
        return True
