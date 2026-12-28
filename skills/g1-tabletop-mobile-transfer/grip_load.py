"""Hysteretic scalar-tactile feedback for G1 Dex3 position setpoints."""

import numpy as np


class GripLoad:
    """Remember first contact per side so a single unloaded frame cannot resume nominal closing."""

    def __init__(self, opened, tight, bounds, regions, force_share):
        self.targets = np.array(opened, dtype=float, copy=True)
        self.goal = np.array(tight, dtype=float, copy=True)
        self.direction = np.sign(self.goal - self.targets)
        self.bounds = np.asarray(bounds, dtype=float)
        self.regions = (regions[0], (regions[1][0],), (regions[1][1],))
        self.groups = (slice(1, 3), slice(3, 5), slice(5, 7))
        self.force_share = (1., *force_share)
        self.seen = [False, False, False]
        self.filtered_by_digit = [0., 0., 0.]
        self.filtered = (0., 0.)
        self.finger_loads = (0., 0.)
        self.last = None
        self.overload_since = None
        self.overload = False
        self.preload = False
        self.loads = (0., 0.)

    def update(self, stamp_ns, forces):
        if stamp_ns is None or self.last is not None and stamp_ns <= self.last:
            return self.targets.copy()
        self.last = stamp_ns
        loads = [max((forces.get(name, 0.) for name in group), default=0.) for group in self.regions]
        self.loads = (loads[0], max(loads[1:]))
        self.finger_loads = tuple(loads[1:])
        if max(loads) > 10.:
            if self.overload_since is None:
                self.overload_since = stamp_ns
            self.overload = stamp_ns - self.overload_since >= 120_000_000
        else:
            self.overload_since = None
        self.targets[0] += np.clip(self.goal[0] - self.targets[0], -.004, .004)
        for i, (group, load) in enumerate(zip(self.groups, loads, strict=True)):
            self.filtered_by_digit[i] += .30 * (load - self.filtered_by_digit[i])
            self.seen[i] |= load > .32
            if not self.seen[i]:
                self.targets[group] += np.clip(self.goal[group] - self.targets[group], -.006, .006)
                continue
            smoothed = self.filtered_by_digit[i]
            low = (3.3 if self.preload else 1.5) * self.force_share[i]
            high = (6.0 if self.preload else 5.5) * self.force_share[i]
            if load > 9.:
                increment = -.004
            elif smoothed > high:
                increment = -.0015
            elif smoothed < low:
                increment = .0042 if self.preload else .0019
            else:
                increment = 0.
            proposed = self.targets[group] + increment * self.direction[group]
            advance = np.minimum((proposed - self.goal[group]) * self.direction[group], .13)
            self.targets[group] = self.goal[group] + advance * self.direction[group]
        self.filtered = (self.filtered_by_digit[0], sum(self.filtered_by_digit[1:]))
        self.targets = np.clip(self.targets, *self.bounds.T)
        return self.targets.copy()
