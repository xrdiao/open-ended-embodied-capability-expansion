"""Bounded unloaded G1 navigation from local observations and the original gait."""
from dataclasses import dataclass
import math
import time
from typing import Callable

import numpy as np

from navigation import LocalPlanner, angle_wrap
from onnx_gait import BODY_JOINTS, VelocityGait
from prepare import load_runtime, policy_paths


class ControlUnavailable(RuntimeError):
    """Enable was refused before sending a request; another owner may be active."""


class PositionGait:
    """Map the 29-joint policy into a named 29/43-channel position interface."""

    def __init__(self, actuators, stand, *, stiffness=1.65, compensation=.90):
        names = [a["name"] for a in actuators]
        if len(names) not in (29, 43) or len(set(names)) != len(names):
            raise ValueError("Expected a named 29/43-channel G1 position interface")
        self.body = [names.index(name) for name in BODY_JOINTS]
        if any(a.get("mode", "position") != "position"
               or a.get("command_unit", "rad") != "rad" for a in actuators):
            raise ValueError("Expected angular position actuators")
        self.limits = np.asarray([a["command_range"] for a in actuators], dtype=float)
        stand = np.asarray(stand, dtype=float)
        gains = np.asarray([a["kp"] for a in actuators])
        if (stand.shape != (len(names),) or not np.isfinite(stand).all()
                or not np.isfinite(self.limits).all() or np.any(self.limits[:, 0] > self.limits[:, 1])
                or not np.isfinite(gains).all() or np.any(gains <= 0)):
            raise ValueError("Expected a finite stand pose, valid limits and positive servo stiffness")
        model, config = policy_paths()
        load_runtime()
        self.gait = VelocityGait(model, config, [actuators[i] for i in self.body],
                                 stand[self.body], stiffness, compensation)

    def command(self, state, velocity, elapsed, blend, hand_hold):
        target = np.asarray(hand_hold, dtype=float).copy()
        target[self.body] = self.gait.command(state.q[self.body], state.dq[self.body],
                                              state.rotation[2], state.omega, velocity, elapsed, blend)
        if not np.isfinite(target).all():
            raise ValueError("Non-finite gait command")
        return np.clip(target, *self.limits.T)


@dataclass(frozen=True)
class State:
    stamp_ns: int
    q: np.ndarray
    dq: np.ndarray
    xy: np.ndarray
    rotation: np.ndarray
    omega: np.ndarray
    planar_speed: float
    support_count: int


@dataclass(frozen=True)
class FreeSpace:
    stamp_ns: int
    obstacle_xy: np.ndarray
    swept_clear: Callable[[np.ndarray, np.ndarray, float], bool]


@dataclass(frozen=True)
class WalkResult:
    status: str
    reason: str
    samples: int
    distance_m: float | None
    control_started: bool
    hold_confirmed: bool


def navigate(io, gait, observe, goal_xy, *, clearance_m, timeout_s=20., tolerance_m=.15,
             max_speed_mps=.35, tilt_limit_deg=14.):
    """Close the loop on a local XY goal using an exclusive, unloaded position session.

    Observe returns current FreeSpace or None and should avoid blocking the 50 Hz loop.
    IO enable may raise ControlUnavailable before acquiring control. Other activation
    failures trigger a stop attempt because the request may already have succeeded.
    """
    goal = np.asarray(goal_xy, dtype=float)
    constraints = np.array([clearance_m, timeout_s, tolerance_m, max_speed_mps, tilt_limit_deg])
    if (goal.shape != (2,) or not np.isfinite(goal).all() or not np.isfinite(constraints).all()
            or np.any(constraints <= 0) or clearance_m < .40 or not .13 <= max_speed_mps <= .5
            or tilt_limit_deg > 18.):
        raise ValueError("Expected a finite local XY goal and supported unloaded walk constraints")
    planner = LocalPlanner(clearance=clearance_m)
    deadline = time.monotonic() + timeout_s
    motion_start = last_stamp = hold_since = unsupported_since = None
    scan_stamp = waypoint = hand_hold = None
    distance = None
    samples = 0
    blocked = requested = started = stop_ok = False
    status, reason = "retryable_failure", "walking deadline reached"
    gait.gait.reset()
    try:
        while time.monotonic() < deadline:
            state = io.read(min(.30, max(0., deadline - time.monotonic())))
            if state is None or (last_stamp is not None and not 0 < state.stamp_ns - last_stamp <= 80_000_000):
                status, reason = "retryable_failure", "missing or discontinuous robot feedback"
                break
            last_stamp = state.stamp_ns
            samples += 1
            distance = float(np.linalg.norm(goal - state.xy))
            if state.rotation[2, 2] < math.cos(math.radians(tilt_limit_deg)):
                status, reason = "safety_abort", "tilt limit exceeded"
                break
            if state.support_count:
                unsupported_since = None
            elif unsupported_since is None:
                unsupported_since = last_stamp
            elif last_stamp - unsupported_since > 120_000_000:
                status, reason = "safety_abort", "sustained loss of foot support"
                break
            steady = (state.support_count == 2 and state.planar_speed < .08
                      and np.linalg.norm(state.omega) < .30
                      and np.linalg.norm(state.dq[gait.body]) < 2.)
            if not started and not steady:
                status, reason = "blocked", "requires quiet double support before enabling"
                break
            if not started and distance > tolerance_m:
                if np.max(np.abs(state.q[gait.body] - gait.gait.stand)) > .25:
                    status, reason = "blocked", "body pose is outside the supported gait startup envelope"
                    break
            command = np.zeros(3)
            if distance <= tolerance_m or blocked:
                if steady and hold_since is None:
                    hold_since = last_stamp
                if not steady:
                    hold_since = None
                if steady and (not started or last_stamp - hold_since >= 300_000_000):
                    if not blocked:
                        status, reason = "reached", "goal tolerance and quiet double support"
                    break
            else:
                hold_since = None
                space = observe(state)
                clear = False
                if space is not None and 0 <= last_stamp - space.stamp_ns <= 400_000_000:
                    if space.stamp_ns != scan_stamp:
                        route = planner.plan(state.xy, goal, space.obstacle_xy)
                        waypoint = None if route is None else route[0]
                        scan_stamp = space.stamp_ns
                    clear = (waypoint is not None and np.linalg.norm(waypoint - state.xy) > .04
                             and space.swept_clear(state.xy, waypoint, clearance_m))
                if not clear:
                    status, reason = "blocked", "no fresh, observed clear swept corridor"
                    if not started:
                        break
                    blocked = True
                else:
                    delta = waypoint - state.xy
                    yaw = math.atan2(state.rotation[1, 0], state.rotation[0, 0])
                    bearing = angle_wrap(math.atan2(delta[1], delta[0]) - yaw)
                    speed = float(np.clip(distance * .65, .13, max_speed_mps))
                    if abs(bearing) < .65:
                        command[0] = speed * math.cos(bearing)
                    command[2] = np.clip(bearing, -.20, .20)
            if not started:
                requested = True
                io.enable()
                started = True
                motion_start = last_stamp
                hand_hold = state.q.copy()
                continue
            elapsed = (last_stamp - motion_start) * 1e-9
            target = gait.command(state, command, elapsed, min(1., elapsed / .75), hand_hold)
            io.publish(state, target)
    except ControlUnavailable as error:
        requested = False
        status, reason = "blocked", str(error)
    except (RuntimeError, ValueError) as error:
        status, reason = "retryable_failure", str(error)
    finally:
        if requested:
            try:
                stop_ok = bool(io.stop())
            except (RuntimeError, ValueError) as error:
                reason += f"; {error}"
            if not stop_ok:
                status = "stop_unconfirmed"
                reason += "; no verified latched position hold"
    return WalkResult(status, reason, samples, distance, started, stop_ok)
