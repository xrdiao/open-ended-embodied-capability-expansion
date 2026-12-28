"""Inspect analog gauges from image-derived front approach poses."""
from argparse import ArgumentParser
from pathlib import Path
import signal

import numpy as np

import mission
from mission import heading_error
from observe import frame
from tiered_inspection import TieredInspection
from tiered_terrain import TieredTerrain


def marker_normal(sample, view):
    _, _, depth, k, (offset, camera), (position, rotation) = sample
    x0, y0, x1, y1 = view["box"]
    if min(x1-x0, y1-y0) < 6:
        return None
    yy, xx = np.mgrid[y0:y1, x0:x1]
    zz = depth[y0:y1, x0:x1]
    good = np.isfinite(zz) & (np.abs(zz-view["depth"]) < .15)
    x, y, z = xx[good], yy[good], zz[good]
    if len(z) < 24:
        return None
    points = np.c_[(x-k[0, 2])*z/k[0, 0], (y-k[1, 2])*z/k[1, 1], z]
    points = (points @ camera.T+offset) @ rotation.T+position
    center = np.median(points, axis=0)
    _, variance, axes = np.linalg.svd(points-center, full_matrices=False)
    n = axes[-1]
    if variance[1] < .015 or variance[-1] > variance[1]*.23 or abs(n[2]) > .38:
        return None
    n = n[:2]/np.linalg.norm(n[:2])
    return n if n@(position[:2]-center[:2]) > 0. else -n


class ViewInspection(TieredInspection):
    def __init__(self, io, policy, config):
        super().__init__(io, policy, config)
        self.face = {}
        self.plan_target = None
        self.plan_end = None
        self.blocked_at = None
        self.progress = None

    def update_view(self, state, **kwargs):
        super().update_view(state, **kwargs)
        sample = frame(self.io, "front")
        if sample is None:
            return
        for target, view in self.last_markers.items():
            if view["stamp_ns"] != sample[0]:
                continue
            n = marker_normal(sample, view)
            if n is None:
                continue
            old = self.face.get(target)
            if old is not None and old@n > .7:
                n = .72*old+.28*n
                n /= np.linalg.norm(n)
            self.face[target] = n

    def flat_route(self, state, target, desired):
        pos = state["pos"][:2]
        if not isinstance(self.terrain, TieredTerrain):
            return None
        if self.plan_target != self.target_key:
            self.plan_target = self.target_key
            self.plan_end = self.waypoint = None
            self.last_plan = 0
        if self.waypoint is not None and np.linalg.norm(self.waypoint-pos) > .30:
            if self.terrain.clearance(pos, self.waypoint):
                return self.waypoint
        self.waypoint = None
        if state["stamp_ns"]-self.last_plan > 540_000_000:
            n = self.face.get(self.target_key)
            self.last_plan = state["stamp_ns"]
            if n is None:
                path, goal = self.terrain.route(pos, target, desired)
            else:
                viewing = target + desired*n
                path, goal = self.terrain.route(pos, viewing, .13)
                if not path and np.linalg.norm(viewing-pos) > .40:
                    path, goal = self.terrain.route(pos, target, desired)
            self.waypoint = path[0] if path else None
            self.plan_end = goal
            self.nav_status = {
                "waypoint": None if not path else path[0].tolist(),
                "route_goal": None if goal is None else goal.tolist(),
                "current_clear": bool(self.terrain.clear(pos)),
                "face_normal": None if n is None else n.tolist(),
            }
        return self.waypoint

    def track(self, state, delta, desired_heading):
        body = state["rot"][:2, :2].T @ delta
        distance = np.linalg.norm(body)
        if distance < .06:
            return np.zeros(3)
        pace = min(.31, .13+.36*distance)
        requested = pace * body/max(distance, .01)
        observed = state["v"][:2]
        corrected = np.clip(requested+.32*(requested-observed), [-.29, -.30], [.34, .30])
        if not self.rotation_clear(state):
            desired_heading = 0.
        yaw = float(np.clip(1.45*desired_heading, -.48, .48))
        return np.array([*corrected, yaw])

    def centered_capture(self, state, key, view):
        pos = state["pos"][:2]
        target = np.asarray(view["xyz"][:2])
        to_target = target-pos
        bearing = heading_error(to_target, state["rot"])
        face = self.face.get(key)
        head_on = face is not None and face@(-to_target/max(np.linalg.norm(to_target), .01)) > .52
        now = state["stamp_ns"]/1e9
        if not head_on or not (.25 < view["depth"] < 1.50 and abs(bearing) < .30):
            self.dwell = None
            return None
        self.phase = "hold_for_capture"
        quiet = np.linalg.norm(state["v"][:2]) < .14 and np.linalg.norm(state["omega"]) < .46
        if quiet:
            self.dwell = now if self.dwell is None else self.dwell
            if now-self.dwell > .28:
                self.ask_capture(key, view, state)
        else:
            self.dwell = None
        return np.zeros(3)

    def command(self, state):
        tilt = np.degrees(np.arccos(np.clip(state["rot"][2, 2], -1, 1)))
        if tilt > 13. or self.recovering and tilt > 8.:
            if not self.recovering:
                self.event("balance_recovery", tilt=float(tilt), support=int(state["odom"].loaded.sum()))
            self.recovering = True
            self.phase = "recover_balance"
            return np.zeros(3)
        self.recovering = False
        now = state["stamp_ns"]/1e9
        pos = state["pos"][:2]
        remaining = [k for k in self.colors if len(self.capture[k]) < self.config.get("captures_per_target", 2)]
        if not remaining:
            self.phase = "acquisition_complete"
            self.done = True
            return np.zeros(3)
        available = [k for k in remaining if k in self.targets and self.best.get(k,{}).get("retry",0)<now]
        if self.target_key not in available:
            self.target_key = min(available, key=lambda k: np.linalg.norm(np.asarray(self.targets[k]["xyz"][:2])-pos)) if available else None
            self.dwell = self.waypoint = self.blocked_at = self.progress = None
            self.search_started = None
            if self.target_key:
                self.event("selected_target", target=self.target_key)
        key = self.target_key
        if key is None:
            self.phase = "visual_search"
            return self.search(state)
        view = self.targets[key]
        target = np.asarray(view["xyz"][:2])
        bearing = heading_error(target-pos, state["rot"])
        if now-view["stamp_ns"]/1e9 < .76:
            hold = self.centered_capture(state, key, view)
            if hold is not None:
                return hold
        normal = self.face.get(key)
        desired = self.config.get("standoff", .90)
        view_goal = target if normal is None else target+desired*normal
        gap = float(np.linalg.norm(view_goal-pos))
        if self.progress is None or gap < self.progress[0]-.12:
            self.progress = gap,now
        if now-self.progress[1] > 22.:
            self.event("target_stalled", target=key, distance=gap, nav=self.nav_status)
            self.best[key] = {"retry": now+18.}
            self.target_key = None
            return np.zeros(3)
        waypoint = self.flat_route(state, target, desired)
        if waypoint is not None:
            self.blocked_at = None
            delta = waypoint-pos
            gait_heading = heading_error(delta, state["rot"])
            if np.linalg.norm(target-pos)<2.0:
                gait_heading = float(np.clip(bearing,-.70,.70))
            self.phase = "approach_observed_target"
            return self.track(state, delta, gait_heading)
        self.phase = "observe_blocked_target"
        self.blocked_at = now if self.blocked_at is None else self.blocked_at
        if now-self.blocked_at > 7.0:
            self.event("target_stalled",target=key,distance=float(np.linalg.norm(target-pos)),nav=self.nav_status)
            self.best[key] = {"retry": now+14.}
            self.target_key = None
        if self.rotation_clear(state):
            return np.array([0.,0.,np.clip(1.9*bearing,-.52,.52)]) if abs(bearing)>.16 else np.zeros(3)
        return np.zeros(3)


if __name__ == "__main__":
    cli = ArgumentParser()
    cli.add_argument("evidence", type=Path)
    cli.add_argument("config", type=Path)
    def interrupt(signum, stack):
        raise KeyboardInterrupt(f"signal {signum}")
    signal.signal(signal.SIGTERM, interrupt)
    mission.Inspection = ViewInspection
    mission.run(cli.parse_args())
