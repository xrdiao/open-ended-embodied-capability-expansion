"""Go2 inspection with fresh, separately observed elevation layers."""
from argparse import ArgumentParser
from collections import deque
from pathlib import Path
from time import monotonic
import signal

import numpy as np

import mission
from adaptive_inspection import AdaptiveInspection
from mission import Inspection, heading_error
from observe import frame, lidar_points, project
from tiered_terrain import TieredTerrain, horizontal_samples


class TieredInspection(AdaptiveInspection):
    def __init__(self, io, policy, config):
        super().__init__(io, policy, config)
        self.recent = deque(maxlen=27)
        self.last_terrain_update = 0
        self.sensor_stamps = dict(front=0, down=0, lidar=0)
        self.previous_route = None

    def update_view(self, state, **kwargs):
        Inspection.update_view(self, state, **kwargs)
        if not self.mapped_after_rise:
            return
        if not isinstance(self.terrain, TieredTerrain):
            self.terrain = TieredTerrain()
        now = state["stamp_ns"]
        empty = np.empty((0, 3))
        for camera in ("front", "down"):
            sample = frame(self.io, camera, self.sensor_stamps[camera])
            if sample is not None:
                self.sensor_stamps[camera] = sample[0]
                stride = 3 if camera == "down" else 4
                self.recent.append((sample[0], horizontal_samples(sample, stride),
                                    project(sample, stride), self.level))
        laser = lidar_points(self.io, self.sensor_stamps["lidar"])
        if laser is not None:
            self.sensor_stamps["lidar"] = laser[0]
            self.recent.append((laser[0], empty, laser[1], self.level))
        if now-self.last_terrain_update < 440_000_000:
            return
        self.last_terrain_update = now
        valid = [item for item in self.recent if 0 <= now-item[0] <= 1_850_000_000
                 and abs(item[3]-self.level) < .12]
        if not valid:
            return
        floors = np.concatenate([item[1] for item in valid])
        hits = np.concatenate([item[2] for item in valid])
        odom = state["odom"]
        self.terrain.update_observations(floors, hits, odom.soles_world[odom.loaded],
                                         self.level, state["pos"][:2])

    def rotation_clear(self, state):
        if not isinstance(self.terrain, TieredTerrain):
            return False
        return super().rotation_clear(state)

    def flat_route(self, state, target, desired):
        if not isinstance(self.terrain, TieredTerrain):
            return None
        return super().flat_route(state, target, desired)

    def command(self, state):
        command = super().command(state)
        if self.phase == "observe_blocked_target" and self.target_key in self.last_markers:
            view = self.last_markers[self.target_key]
            error = heading_error(np.asarray(view["xyz"][:2])-state["pos"][:2], state["rot"])
            if abs(error) > .20 and self.rotation_clear(state):
                return np.array([0., 0., np.clip(2.5*error, -.49, .49)])
        return command

    def execute(self, ctx):
        initial = self.io.latest["q"].copy()
        result = super().execute(ctx)
        state = self.io.latest
        if (state is not None and self.io.enabled is True and not self.io.fault
                and state["rot"][2, 2] > .98 and np.linalg.norm(state["v"]) < .16
                and state["odom"].loaded.sum() >= 3):
            self.lower_before_release(state, initial)
        return result

    def lower_before_release(self, state, resting_joints):
        start = state["stamp_ns"]
        initial = state["q"].copy()
        stamp = start
        until = monotonic() + 12.
        while monotonic() < until:
            self.io.spin(.005)
            sample = self.io.update()
            if sample is None or sample["stamp_ns"] <= stamp:
                continue
            stamp = sample["stamp_ns"]
            if sample["rot"][2, 2] < .965 or self.io.fault or sample["odom"].loaded.sum() < 2:
                self.event("lower_before_release_interrupted")
                return
            u = min(1., (stamp-start)/3_000_000_000)
            blend = u*u*(3.-2.*u)
            self.io.publish((1.-blend)*initial+blend*resting_joints, sample, kp=44., kd=1.8)
            if stamp-start >= 3_500_000_000:
                self.event("lower_before_release", loaded=int(sample["odom"].loaded.sum()))
                return


if __name__ == "__main__":
    cli = ArgumentParser()
    cli.add_argument("evidence", type=Path)
    cli.add_argument("config", type=Path)
    def interrupt(signum, stack):
        raise KeyboardInterrupt(f"signal {signum}")
    signal.signal(signal.SIGTERM, interrupt)
    mission.Inspection = TieredInspection
    mission.run(cli.parse_args())
