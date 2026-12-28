"""Go2 inspection adaptation for updated local relief and separated steering."""
from pathlib import Path
from time import monotonic
import argparse
import signal

import numpy as np
from scipy.spatial import cKDTree
import mission
from mission import Inspection, heading_error
from observe import frame, lidar_points, project


class RecentRelief:
    def __init__(self):
        self.frames = {}
        self.tree = None
        self.z = np.empty(0)
        self.level = 0.

    def update(self, io, state, level):
        self.level = level
        now = state["stamp_ns"]
        for camera, stride in (("down", 4), ("front", 6)):
            old = self.frames.get(camera, (0, None))[0]
            sample = frame(io, camera, old)
            if sample is not None:
                self.frames[camera] = (sample[0], project(sample, stride))
        source = lidar_points(io, self.frames.get("lidar", (0, None))[0])
        if source is not None:
            self.frames["lidar"] = source
        clouds = [points for stamp, points in self.frames.values() if 0 <= now - stamp < 700_000_000]
        self.tree = None
        if not clouds:
            return
        points = np.concatenate(clouds)
        near = np.linalg.norm(points[:, :2] - state["pos"][:2], axis=1) < 1.8
        points = points[near & (np.abs(points[:, 2] - level) < .26)]
        if len(points) >= 8:
            self.tree = cKDTree(points[:, :2])
            self.z = points[:, 2]

    def height(self, xy, fallback):
        if self.tree is None:
            return np.full(len(xy), self.level)
        radius, ids = self.tree.query(xy, k=5)
        valid = (radius < .19) & (ids < len(self.z))
        heights = self.z[np.minimum(ids, len(self.z)-1)]
        lowest = np.min(np.where(valid, heights, np.inf), axis=1)
        result = np.where(valid.sum(axis=1) >= 2, lowest, self.level)
        return np.clip(result, self.level - .18, self.level + .18)


class AdaptiveInspection(Inspection):
    def __init__(self, io, policy, config):
        super().__init__(io, policy, config)
        self.relief = RecentRelief()
        self.recovering = False

    def update_view(self, state, **kwargs):
        super().update_view(state, **kwargs)
        self.relief.update(self.io, state, self.level)
        if self.mapped_after_rise:
            self.terrain.height = self.relief.height

    def steer(self, state, angle, distance):
        if abs(angle) > .30:
            yaw = np.sign(angle) * np.clip(1.65 * abs(angle), .36, .54)
            return np.array([0., 0., yaw]) if self.rotation_clear(state) else np.zeros(3)
        pace = self.config.get("speed", .28)
        return np.array([min(pace, max(.20, .8 * distance)), 0., np.clip(1.1 * angle, -.26, .26)])

    def command(self, state):
        tilt = np.degrees(np.arccos(np.clip(state["rot"][2, 2], -1, 1)))
        if tilt > 13. or self.recovering and tilt > 8.:
            if not self.recovering:
                self.event("balance_recovery", tilt=float(tilt), support=int(state["odom"].loaded.sum()))
            self.recovering = True
            self.phase = "recover_balance"
            return np.zeros(3)
        self.recovering = False
        command = super().command(state)
        return np.clip(command, [-.28, -.16, -.54], [.28, .16, .54])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("evidence", type=Path)
    parser.add_argument("config", type=Path)
    def interrupt(signum, stack):
        raise KeyboardInterrupt(f"signal {signum}")
    signal.signal(signal.SIGTERM, interrupt)
    mission.Inspection = AdaptiveInspection
    mission.run(parser.parse_args())
