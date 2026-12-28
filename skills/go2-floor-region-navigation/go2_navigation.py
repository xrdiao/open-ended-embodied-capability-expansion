"""Target-driven navigation on public Go2 onboard ROS feedback."""
from collections import deque
from dataclasses import dataclass
from time import monotonic

import numpy as np

from floor_regions import detect_regions
from observe import COLORS, frame, lidar_points, markers, project
from policy import Go2RoughPolicy, NOMINAL
from support_sweep import build_footprint, sweep_rejection
from tiered_terrain import TieredTerrain, horizontal_samples

NS = 1_000_000_000


@dataclass(frozen=True)
class Goal:
    identifier: str
    color: str
    dwell_s: float = .8

    def __post_init__(self):
        if not self.identifier or self.color not in COLORS or not np.isfinite(self.dwell_s) or self.dwell_s < .8:
            raise ValueError("Expected ID, supported floor color and dwell >= 0.8 s")


def tilt_deg(state):
    return float(np.degrees(np.arccos(np.clip(state["rot"][2, 2], -1, 1))))


def heading(state, xy):
    body = state["rot"][:2, :2].T @ (xy-state["pos"][:2])
    return np.arctan2(body[1], body[0])


class Navigator:
    """Owns one public IO and accepts new goals in its current local epoch."""

    def __init__(self, io, policy, emit, *, speed=.34):
        if not np.isfinite(speed) or not .22 <= speed <= .48:
            raise ValueError("Expected speed in [0.22, 0.48] m/s")
        self.io, self.policy, self.emit, self.speed = io, policy, emit, speed
        self.terrain, self.footprint = TieredTerrain(), None
        self.clouds = deque(maxlen=84)
        self.sole_history = deque(maxlen=55)
        self.regions = deque(maxlen=25)
        self.seen = dict(front=0, down=0, lidar=0)
        self.level = 0.
        self.policy_velocity = np.zeros(3)
        self.measured_speed = 0.
        self.smoothed_command = np.zeros(3)
        self.last_state = self.last_log = 0
        self.last_wall = monotonic()
        self.peak_tilt, self.min_height, self.support_loss = 0., np.inf, None
        self.ready, self.resting, self.reached_region = False, None, None

    def feedback(self, until):
        while monotonic() < until:
            self.io.spin(.005)
            state = self.io.update()
            if self.io.fault:
                raise RuntimeError(self.io.fault)
            if state is None or state["stamp_ns"] <= self.last_state:
                if monotonic()-self.last_wall > 1.25:
                    raise TimeoutError("No fresh synchronized public feedback")
                continue
            self.last_state, self.last_wall = state["stamp_ns"], monotonic()
            return state
        raise TimeoutError("Navigation wall deadline")

    def posture(self, state, *, check_height=True):
        loaded = state["odom"].loaded
        if loaded.any():
            self.level = float(np.median(state["odom"].soles_world[loaded, 2]))
        now = state["stamp_ns"]
        tilt, height = tilt_deg(state), float(state["pos"][2]-self.level)
        self.peak_tilt = max(self.peak_tilt, tilt)
        if check_height:
            self.min_height = min(self.min_height, height)
        if tilt > 23 or (check_height and height < .16):
            raise RuntimeError(f"Instability limit: tilt={tilt:.1f}, height={height:.3f}")
        if check_height and loaded.sum() < 2:
            self.support_loss = now if self.support_loss is None else self.support_loss
            if now-self.support_loss > .24*NS:
                raise RuntimeError("Sustained loss of multi-foot support")
        else:
            self.support_loss = None
        return tilt, height

    def rise(self, until):
        self.last_wall = monotonic()
        while True:
            state = self.feedback(until)
            if (self.io.enabled is False and frame(self.io, "front") is not None
                    and frame(self.io, "down") is not None and lidar_points(self.io, 0) is not None):
                break
        self.resting = state["q"].copy()
        self.io.enable()
        start = state["stamp_ns"]
        self.emit("rise_start", stamp_ns=start)
        while True:
            state = self.feedback(until)
            t = (state["stamp_ns"]-start)/NS
            self.posture(state, check_height=t > 2.8)
            if t > .6 and self.io.enabled is False:
                raise RuntimeError("Driver disabled during rise")
            u = np.clip(t/2.6, 0, 1)
            blend = u*u*(3-2*u)
            self.io.publish((1-blend)*self.resting+blend*NOMINAL, state, kp=55., kd=2.)
            if t >= 3.4:
                self.ready = True
                self.rise_complete = state["stamp_ns"]
                return state

    def observe(self, state, goal):
        now = state["stamp_ns"]
        for camera in ("front", "down"):
            sample = frame(self.io, camera, self.seen[camera])
            if sample is None:
                continue
            self.seen[camera] = sample[0]
            stride = 4 if camera == "front" else 3
            self.clouds.append((sample[0], horizontal_samples(sample, stride),
                                project(sample, stride), self.level))
            regions = detect_regions(sample, goal.color, self.level)
            if regions:
                region = regions[0]
                self.regions.append(region)
                self.views += 1
                if self.views == 1 or self.views % 7 == 0:
                    self.emit("floor_region", goal=goal.identifier, camera=camera,
                              stamp_ns=region.stamp_ns, center=region.center.tolist(),
                              radius=region.radius, area=region.area, complete=region.complete)
            if camera == "front":
                hint = markers(sample, {goal.identifier: goal.color}).get(goal.identifier)
                if hint:
                    self.marker = sample[0], np.asarray(hint["xyz"][:2])
        cloud = lidar_points(self.io, self.seen["lidar"])
        if cloud is not None:
            self.seen["lidar"] = cloud[0]
            points = cloud[1]
            floor = points[np.abs(points[:, 2]-self.level) < .052]
            self.clouds.append((cloud[0], floor, points, self.level))
        recent = [item for item in self.clouds
                  if 0 <= now-item[0] <= 4.3*NS and abs(item[3]-self.level) < .13]
        if recent:
            support = np.concatenate([item[1] for item in recent])
            hits = np.concatenate([item[2] for item in recent])
            odom = state["odom"]
            feet = odom.soles_world[odom.loaded]
            self.sole_history.append((now, feet.copy()))
            contacts = np.concatenate([xyz for stamp, xyz in self.sole_history if now-stamp <= 3.1*NS])
            contacts = contacts[np.abs(contacts[:,2]-self.level) < .085]
            self.terrain.update_observations(support, hits, contacts, self.level, state["pos"][:2])
            self.footprint = build_footprint(self.terrain, support_radius=.23)


    def region_at(self, state, *, near=False):
        now, xy = state["stamp_ns"], state["pos"][:2]
        recent = [r for r in self.regions if 0 <= now-r.stamp_ns <= (4. if near else 8.)*NS
                  and abs(r.elevation-self.level) < .15]
        if near:
            inside = [r for r in recent if r.signed_margin(xy) >= .025]
            return max(inside, key=lambda r: r.stamp_ns, default=None)
        return max(recent, key=lambda r: r.area*(1.12 if r.complete else 1.)*np.exp(-(now-r.stamp_ns)/(6*NS)), default=None)

    def steer(self, state, xy):
        distance = np.linalg.norm(state["pos"][:2]-xy)
        error = heading(state, xy)
        yaw = float(np.clip(1.85*error, -.55, .55)) if abs(error) > .12 else 0.
        if abs(error) > .55:
            return np.array([0., 0., yaw])
        forward = min(self.speed, max(.23, 2.2*distance))
        if abs(yaw) > .30:
            forward = min(forward, .26)
        return np.array([forward, 0., np.clip(yaw, -.18, .18)])

    def explore(self, state):
        xy = state["pos"][:2]
        now = state["stamp_ns"]
        elapsed = (now-self.search_start)/NS
        if self.marker is not None and now-self.marker[0] < 7*NS:
            gap = np.linalg.norm(self.marker[1]-xy)
            if gap > .85:
                route, _ = self.terrain.route(xy, self.marker[1], .65)
                if route and np.linalg.norm(route[0]-xy) > .07:
                    self.mode = "explore_visual_hint"
                    return self.steer(state, route[0])
        if elapsed >= 11.:
            if self.frontier is None or np.linalg.norm(self.frontier-xy) < .32:
                choices = []
                for a in np.linspace(-np.pi, np.pi, 8, endpoint=False):
                    target = xy+2.5*np.array([np.cos(a), np.sin(a)])
                    route, end = self.terrain.route(xy, target, 0.)
                    if not route:
                        continue
                    gap = np.linalg.norm(end-xy)
                    if gap < .42:
                        continue
                    separation = min((np.linalg.norm(end-p) for p in self.visited), default=3.)
                    choices.append((gap+min(separation, 2.)*.75, end))
                if choices:
                    self.frontier = max(choices, key=lambda item: item[0])[1]
                    self.visited.append(xy.copy())
            if self.frontier is not None:
                route, _ = self.terrain.route(xy, self.frontier, 0.)
                if route and np.linalg.norm(route[0]-xy) > .07:
                    self.mode = "explore_observed_route"
                    return self.steer(state, route[0])
                self.frontier = None
        self.mode = "scan"
        return np.array([0., 0., .61])

    def decide(self, state):
        xy = state["pos"][:2]
        if self.region_at(state, near=True) is not None:
            self.mode = "settle_inside_region"
            return np.zeros(3)
        region = self.region_at(state)
        if region is not None:
            self.closest_goal = min(self.closest_goal, float(np.linalg.norm(region.center-xy)))
            if self.terrain.clearance(xy, region.center):
                self.mode = "approach_floor_region"
                return self.steer(state, region.center)
            route, _ = self.terrain.route(xy, region.center, 0.)
            if route and np.linalg.norm(route[0]-xy) > .065:
                self.mode = "route_to_floor_region"
                return self.steer(state, route[0])
            self.mode = "observe_blocked_region"
            return np.array([0., 0., np.clip(2.0*heading(state, region.center), -.64, .64)])
        return self.explore(state)

    def guarded(self, state, command, tilt):
        if not np.any(command):
            return command, None
        now = state["stamp_ns"]
        if (self.footprint is None or now-self.seen["lidar"] > 1.35*NS
                or now-max(self.seen["front"], self.seen["down"]) > 1.35*NS):
            return np.zeros(3), "range_feedback_unavailable"
        if tilt > 14.:
            return np.zeros(3), "tilt_recovery"
        rejection = sweep_rejection(self.terrain, self.footprint, state, command, self.level)
        if rejection and command[0] > 0 and abs(command[2]) > .19:
            turn = np.array([0., 0., command[2]])
            if sweep_rejection(self.terrain, self.footprint, state, turn, self.level) is None:
                return turn, rejection
        return (np.zeros(3), rejection) if rejection else (command, None)

    def navigate(self, goal, *, sim_s=55., wall_s=170.):
        if not (np.isfinite(sim_s) and np.isfinite(wall_s) and sim_s > 0 and wall_s > 0):
            raise ValueError("Expected positive simulation and wall deadlines")
        deadline = monotonic()+wall_s
        self.regions.clear()
        self.marker = self.frontier = self.reached_region = None
        self.visited = []
        self.views, self.closest_goal = 0, np.inf
        state = self.rise(deadline) if not self.ready else self.feedback(deadline)
        start = self.search_start = state["stamp_ns"]
        dwell_start = next_observation = rejection = None
        previous_sample = start
        plan = np.zeros(3)
        self.emit("goal_start", goal=goal.identifier, color=goal.color, stamp_ns=start)
        while monotonic() < deadline:
            now = state["stamp_ns"]
            if now-start > sim_s*NS:
                break
            tilt, height = self.posture(state)
            if dwell_start is not None and now-previous_sample > .09*NS:
                dwell_start = None
            previous_sample = now
            if self.io.enabled is False:
                raise RuntimeError("Driver disabled during navigation")
            if next_observation is None or now >= next_observation:
                self.observe(state, goal)
                plan = self.decide(state)
                next_observation = now+.24*NS
            near = self.region_at(state, near=True)
            speed, omega = np.linalg.norm(state["v"]), np.linalg.norm(state["omega"])
            loaded = int(state["odom"].loaded.sum())
            quiet = tilt <= 15. and speed <= .14 and omega <= .45 and loaded >= 3 and height >= .20
            if near is not None:
                plan = np.zeros(3)
                if quiet:
                    dwell_start = now if dwell_start is None else dwell_start
                else:
                    dwell_start = None
            else:
                dwell_start = None
            self.measured_speed = .9*self.measured_speed + .1*min(speed, 1.)
            plan_now = plan.copy()
            if plan_now[0] > 0.:
                scale = np.clip(1.-1.15*max(0., self.measured_speed-.32), .57, 1.)
                plan_now[0] *= scale
            allowed, rejection = self.guarded(state, plan_now, tilt)
            if rejection or near is not None:
                self.smoothed_command = allowed.copy()
            else:
                self.smoothed_command += np.clip(allowed-self.smoothed_command, -.032, .032)
            command, _ = self.guarded(state, self.smoothed_command, tilt)
            blend = float(np.clip((now-self.rise_complete)/(1.7*NS), 0., 1.))
            command = command * (.50+.50*blend)
            if isinstance(self.policy, Go2RoughPolicy):
                self.policy_velocity = .68*self.policy_velocity+.32*np.clip(state["v"], -.65, .65)
                target = self.policy.target(dict(state, v=self.policy_velocity), command,
                                            lambda xy: np.full(len(xy), self.level))
            else:
                target = self.policy.target(state, command)
            target = blend*target+(1-blend)*NOMINAL
            if near is not None:
                target = .10*target+.90*NOMINAL
            self.io.publish(target, state, kp=self.policy.kp, kd=self.policy.kd)
            if now-self.last_log > .85*NS:
                self.last_log = now
                self.emit("navigation_sample", goal=goal.identifier, stamp_ns=now, mode=self.mode,
                          xy=state["pos"][:2].tolist(), yaw=float(np.arctan2(state["rot"][1,0], state["rot"][0,0])),
                          command=command.tolist(), rejection=rejection, speed=float(speed), height=height,
                          tilt_deg=tilt, support=loaded, support_z=self.level,
                          margin=None if near is None else near.signed_margin(state["pos"][:2]),
                          region_views=self.views, clock_lag_ns=self.io.clock-now,
                          effort=float(np.max(np.abs(state["command_feedback"]))))
            if dwell_start is not None and now-dwell_start >= goal.dwell_s*NS:
                self.reached_region = near
                result = dict(ok=True, status="reached", goal=goal.identifier, stamp_ns=now,
                              dwell_s=(now-dwell_start)/NS, height=height, tilt_deg=tilt,
                              speed=float(speed), omega=float(omega), support=loaded,
                              region_stamp_ns=near.stamp_ns, margin=near.signed_margin(state["pos"][:2]))
                self.emit("goal_reached", **result)
                return result
            state = self.feedback(deadline)
        return dict(ok=False, status="blocked" if self.views else "target_unobserved",
                    goal=goal.identifier, reason=rejection or "navigation_simulation_deadline",
                    region_views=self.views,
                    closest_goal=None if not np.isfinite(self.closest_goal) else self.closest_goal)

    def lower(self):
        """Settle into the measured resting posture before disabling torque."""
        state = self.io.latest
        if (not self.ready or state is None or not self.io.enabled or self.io.fault
                or tilt_deg(state) > 12. or np.linalg.norm(state["v"]) > .14
                or state["odom"].loaded.sum() < 3):
            return False
        start, initial = state["stamp_ns"], state["q"].copy()
        self.last_wall = monotonic()
        deadline = monotonic()+16.
        while monotonic() < deadline:
            state = self.feedback(deadline)
            tilt, _ = self.posture(state, check_height=False)
            if tilt > 17. or not self.io.enabled:
                return False
            u = np.clip((state["stamp_ns"]-start)/(3.*NS), 0, 1)
            mix = u*u*(3-2*u)
            self.io.publish((1-mix)*initial+mix*self.resting, state, kp=44., kd=1.8)
            if state["stamp_ns"]-start >= 3.45*NS:
                return True
        return False
