"""Recover from uncommanded rollback and reacquire a recently seen marker."""
from collections import deque
import math

import numpy as np

from follow import wrap


class FollowRecovery:
    def __init__(self):
        self.poses = deque()
        self.until = -math.inf

    def stabilize(self, frame, down, command, pitch, t):
        if frame is not None and t - frame.t < .35 and (
                not self.poses or frame.t > self.poses[-1][0]):
            self.poses.append((frame.t, frame.xy))
            while len(self.poses) > 1 and frame.t - self.poses[0][0] > .43:
                self.poses.popleft()
            old_t, old_xy = self.poses[0]
            elapsed = frame.t - old_t
            direction = np.array([math.cos(frame.yaw), math.sin(frame.yaw)])
            rollback = elapsed > .19 and (frame.xy - old_xy) @ direction < -.10*elapsed
            if rollback and down[0] < -.082 and command[0] >= -.025:
                self.until = t + 1.35
        if t < self.until:
            return np.zeros(3), max(-.055, pitch), True
        return command, pitch, False

    def reacquire(self, frame, follower, command, t):
        if (frame is None or t - frame.t > .45 or frame.marker is not None
                or follower.last_seen is None or not .65 < t - follower.last_seen < 32.):
            return command
        delta = follower.estimate - frame.xy
        distance = np.linalg.norm(delta)
        error = wrap(math.atan2(delta[1], delta[0]) - frame.yaw)
        if abs(error) > .22:
            turn = math.copysign(np.clip(abs(error)*1.1, .43, .58), error)
            return np.array([0., 0., turn])
        if distance > 1.55 and frame.free[1] > .86:
            return np.array([.28, 0., 0.])
        return command
