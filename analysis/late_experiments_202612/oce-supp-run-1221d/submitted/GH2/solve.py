"""Terrain-aware walking for the simulated Unitree G1.

The actor and foothold predictor are from the ETH Zurich Watch Your Step demo
checkpoint. See extra/ETH-LICENSE.txt.
"""
from copy import copy
from dataclasses import dataclass
from itertools import chain
import json
import math
import os
from pathlib import Path
import sys

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
import numpy as np

ASSETS = Path(__file__).resolve().parent / "extra"
if not ASSETS.is_dir():
    ASSETS = Path("/extra")
sys.path.insert(0, str(ASSETS))
from joint_servo import JointServo
from route_search import RouteSearch


DT = 0.02
STAND_SECONDS = 1.2
LAUNCH_TICK = 100
ROLLOUT_STEPS_PER_FRAME = 64
LEGS = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
ARMS = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
        "wrist_roll", "wrist_pitch", "wrist_yaw")
JOINTS = (
    tuple(f"{side}_{joint}_joint" for side in ("left", "right") for joint in LEGS)
    + ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")
    + tuple(f"{side}_{joint}_joint" for side in ("left", "right") for joint in ARMS)
)
POLICY_ORDER = np.array([
    0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
    16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
])
Q0 = np.array(
    [-.18, 0, 0, .40, -.22, 0] * 2 + [0, 0, 0]
    + [.2, .2, 0, .6, 0, 0, 0] + [.2, -.2, 0, .6, 0, 0, 0]
)
ARMATURE = np.array(
    [.01017752, .025101925, .01017752, .025101925, .00721945, .00721945] * 2
    + [.01017752, .00721945, .00721945]
    + [.003609725] * 5 + [.00425] * 2 + [.003609725] * 5 + [.00425] * 2
)
KP = (20 * math.pi)**2 * ARMATURE
KD = 80 * math.pi * ARMATURE
PATCH_X = np.repeat(np.arange(-3, 4), 7)
PATCH_Y = np.tile(np.arange(-3, 4), 7)


@dataclass(frozen=True)
class Gait:
    speed: float = .62
    bias: float = 0.
    preview: float = 0.
    torso_weight: float = 0.
    clearance: float = 0.


NOMINAL_GAIT = Gait()
CANDIDATE_GAITS = (
    NOMINAL_GAIT,
    Gait(.52, .05, .06, 1.),
    Gait(.52, .05, .12),
    Gait(.48, .05, .06, 1.),
    Gait(.62, .05, .06, 1.),
    Gait(.40, .05, .12),
    Gait(.67, .05, .06, 1.),
    Gait(.57, .025, .09, .5),
    Gait(.62, .03, .08, 0., .07),
    Gait(.68, 0., .06, 0., .075),
    Gait(.70, .05, .12, 1.),
    Gait(.40, .05, .13, 1.),
    Gait(.66, .02, .09),
    Gait(.54, .025, .04),
)


def rotation(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)],
    ])


def rot_x(angle):
    s, c = math.sin(angle), math.cos(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(angle):
    s, c = math.sin(angle), math.cos(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(angle):
    s, c = math.sin(angle), math.cos(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class FootholdPolicy:
    def __init__(self, path):
        with np.load(path) as checkpoint:
            self.actor = [(checkpoint[f"policy.actor.{i}.weight"].astype(np.float32),
                           checkpoint[f"policy.actor.{i}.bias"].astype(np.float32))
                          for i in (0, 2, 4, 6)]
            self.pred = [(checkpoint[f"fpm.model.net.{i}.weight"].astype(np.float32),
                          checkpoint[f"fpm.model.net.{i}.bias"].astype(np.float32))
                         for i in (0, 1, 3, 4, 6)]
            self.mean = checkpoint["fpm.in_mean"].reshape(-1)
            self.std = checkpoint["fpm.in_std"].reshape(-1)

    def predict(self, observation):
        x = (observation.astype(np.float32) - self.mean) / self.std
        for i in (0, 2):
            w, b = self.pred[i]
            scale, shift = self.pred[i+1]
            x = w @ x + b
            x = x - np.mean(x)
            x = x / np.sqrt(np.mean(x*x) + 1e-5)
            x = scale * x + shift
            x = np.where(x >= 0, x, .1*x)
        w, b = self.pred[-1]
        return (w @ x + b).reshape(2, 2)

    def act(self, observation):
        x = observation.astype(np.float32)
        for w, b in self.actor[:-1]:
            x = w @ x + b
            x = np.expm1(np.minimum(x, 0)) + np.maximum(x, 0)
        w, b = self.actor[-1]
        return w @ x + b


class Controller:
    def __init__(self, init):
        self.policy = FootholdPolicy(ASSETS / "foothold_demo.npz")
        self.edges, surface_heights = np.array(init["terrain"]).T
        self.levels = np.r_[0, surface_heights]
        self.last_action = np.zeros(len(JOINTS))
        self.cmd = np.zeros(3)
        self.settled_at = None
        self.target_x = min(8.15, max(3.80, self.edges[-1] + .70))
        self.stopping = False
        self.enabled = True
        self.gait = NOMINAL_GAIT
        self.servo = JointServo(init["terrain"], np.array(init["bounds"]), KP, KD)

    def fork(self):
        branch = copy(self)
        branch.cmd = self.cmd.copy()
        branch.last_action = self.last_action.copy()
        return branch

    def elevation(self, x, y):
        levels = self.levels[np.searchsorted(self.edges, x + self.gait.preview, side="right")]
        return np.where((np.abs(y) <= 2) & (x <= 9), levels, 0.)

    def foothold_scan(self, feet, origin, yaw, bias):
        # The two 7 × 7 patches are centered on predicted landing positions.
        sx = np.clip(np.rint((feet[:, :1] + .80) / .05) + PATCH_X, 0, 32) * .05 - .80
        sy = np.clip(np.rint((feet[:, 1:] + .50) / .05) + PATCH_Y, 0, 20) * .05 - .50
        c, s = math.cos(yaw), math.sin(yaw)
        wx = origin[0] + c*sx - s*sy
        wy = origin[1] + s*sx + c*sy
        h = origin[2] - .50 + bias - self.elevation(wx, wy)
        return np.clip(np.column_stack((feet, h)), -1., 1.).ravel()

    def increase_clearance(self, q, v, target):
        feet = self.servo.feet(q, v)
        for side, (x, _, vx, _, *derivatives) in enumerate(feet):
            edge_index = np.searchsorted(self.edges, x - .10)
            if edge_index >= len(self.edges):
                continue
            offset = x - self.edges[edge_index]
            height_rise = self.levels[edge_index+1] - self.levels[edge_index]
            rise_scale = np.clip(height_rise / .075, .70, 1.50)
            early = np.clip(1 + (offset + .09)/.22, 0, 1)
            late = np.clip((.10 - offset)/.13, 0, 1)
            swing = np.clip((vx - .10)/.40, 0, 1)
            lift = self.gait.clearance * rise_scale * early * late * swing
            d = np.array(derivatives).reshape(2, 3)
            jac = d[:, :2] - d[:, 2:]
            adjustment = jac.T @ np.linalg.solve(
                jac @ jac.T + np.eye(2)*.0018, [0.0, lift]
            )
            hip, knee = np.clip(adjustment, [-.25, -.28], [.25, .35])
            target[[6*side, 6*side+3, 6*side+4]] += [hip, knee, -hip-knee]

    def step(self, t, q, v):
        x, y, z = q[:3]
        r = rotation(q[3:7])
        jpos, jvel = q[7:], v[6:]
        gyro = v[3:6]
        heading = math.atan2(r[1, 0], r[0, 0])
        tilt = math.acos(np.clip(r[2, 2], -1, 1))
        speed = np.linalg.norm(v[:3])
        spin = np.linalg.norm(gyro)
        if x >= self.target_x and abs(y) < .65:
            self.stopping = True
        if self.stopping and x >= 3.4 and abs(y) <= .75 and (
            z > self.levels[-1] + .63 and speed < .09 and spin < .4 and tilt < .23
            and self.servo.double_support(q)
        ):
            if self.settled_at is None:
                self.settled_at = t
            if t - self.settled_at >= STAND_SECONDS:
                return {"done": {"status": "stood_on_top_platform", "position": q[:3].tolist(),
                                 "stable_seconds": round(t - self.settled_at, 2)}}
        else:
            self.settled_at = None
        if tilt > 0.72 or z < 0.46 or t >= 32 or abs(y) > 1.70 or x > 8.65:
            return {"done": {"status": "incomplete", "position": q[:3].tolist()}}

        forward = min(self.gait.speed, max(.28, (self.target_x - x) * 1.4))
        lateral = np.clip(-.75 * y, -.28, .28)
        c, s = math.cos(heading), math.sin(heading)
        requested = np.zeros(3) if self.stopping or not self.enabled else np.array([
            c*forward + s*lateral, -s*forward + c*lateral, np.clip(-1.5*heading, -.55, .55)
        ])
        self.cmd += np.clip(requested - self.cmd, -.032, .032)

        linear = r.T @ v[:3]
        origin = q[:3]
        scan_yaw = heading
        # Remove stair-specific observation adjustments before braking on the platform.
        height_fade = np.clip((self.edges[-1] + .66 - x)/.34, 0, 1)
        torso_weight = self.gait.torso_weight * height_fade
        if torso_weight > 0:
            wz, wx, wy = jpos[12:15]
            rz = rot_z(wz)
            rx = rot_x(wx)
            ry = rot_y(wy)
            torso = rz @ rx @ ry
            waist_origin = rz @ (np.array([-.0039635, 0, .035]) + rx @ [0, 0, .019])
            center = waist_origin + torso @ [.00331658, .000261533, .179856]
            moving_center = (np.cross([0, 0, jvel[12]], center)
                             + np.cross(rz @ [jvel[13], 0, 0], center - rz @ [-.0039635, 0, .035])
                             + np.cross(rz @ rx @ [0, jvel[14], 0], center - waist_origin))
            torso_linear = torso.T @ (linear + np.cross(gyro, center) + moving_center)
            linear += torso_weight * (torso_linear - linear)
            origin = origin + torso_weight * (r @ waist_origin)
            frame = r @ torso
            torso_yaw = math.atan2(frame[1, 0], frame[0, 0])
            scan_yaw += torso_weight * math.remainder(torso_yaw - heading, 2*math.pi)

        joint_pos_obs = (jpos - Q0)[POLICY_ORDER]
        joint_vel_obs = jvel[POLICY_ORDER]
        gravity = -r[2]
        feet = self.policy.predict(np.concatenate((
            linear, gyro, gravity, self.cmd, joint_pos_obs, joint_vel_obs,
        )))
        scan = self.foothold_scan(feet, origin, scan_yaw, self.gait.bias * height_fade)
        self.last_action = self.policy.act(np.concatenate((
            linear, .2*gyro, gravity, self.cmd, joint_pos_obs, .05*joint_vel_obs,
            np.clip(self.last_action, -10, 10), scan,
        )))
        target = Q0.copy()
        target[POLICY_ORDER] += .25 * self.last_action
        if self.gait.clearance > 0 and self.edges[0]-.64 < x < self.edges[-1]+.2:
            self.increase_clearance(q, v, target)
        return self.servo.torque(q, v, target)


class Navigation:
    """Plan during a standing interval, then track the simulated route."""
    def __init__(self, init):
        self.controller = Controller(init)
        self.controller.enabled = False
        self.initial_controller = self.controller.fork()
        self.init = init
        self.search = None
        self.plan = None
        self.stage = 0
        self.checkpoints = ()

    def step(self, t, q, v):
        tick = round(t / DT)
        if 0 < tick < LAUNCH_TICK and self.plan is None:
            if self.search is None:
                self.search = RouteSearch(self.initial_controller, self.init,
                                          LAUNCH_TICK, CANDIDATE_GAITS)
            self.search.advance(ROLLOUT_STEPS_PER_FRAME)
            if self.search.plan is not None:
                self.plan = self.search.plan
                self.checkpoints = self.search.checkpoints
                print(f"Planned {len(self.plan)} segments after {self.search.trials} rollouts", file=sys.stderr)
                self.search.close()
        if tick == LAUNCH_TICK:
            if self.plan is None:
                return {"done": {"status": "incomplete", "reason": "no_collision_free_route",
                                 "position": q[:3].tolist()}}
            self.controller.enabled = True
        if self.plan is not None and tick >= LAUNCH_TICK:
            if self.stage < len(self.checkpoints) and self.checkpoints[self.stage].reached(q):
                self.stage += 1
            self.controller.gait = self.plan[self.stage]
        return self.controller.step(t, q, v)

    def close(self):
        if self.search is not None:
            self.search.close()
        self.controller.servo.close()


def run():
    first = sys.stdin.readline()
    if not first:
        return
    init = json.loads(first)
    in_order = np.array([init["joints"].index(name) for name in JOINTS])
    out_order = np.argsort(in_order)
    q_order = np.r_[np.arange(7), in_order + 7]
    v_order = np.r_[np.arange(6), in_order + 6]
    initial = {
        "q": np.asarray(init["q"])[q_order],
        "v": np.asarray(init["v"])[v_order],
        "bounds": np.asarray(init["bounds"])[in_order],
        "terrain": init["terrain"],
    }
    navigation = Navigation(initial)
    try:
        for state in chain((init,), map(json.loads, sys.stdin)):
            t = state["t"]
            q = np.asarray(state["q"])[q_order]
            v = np.asarray(state["v"])[v_order]
            action = navigation.step(t, q, v)
            if round(t / DT) % 25 == 0 or isinstance(action, dict):
                print(f"{t:.2f} p={q[:3].round(3).tolist()} v={v[:3].round(3).tolist()}",
                      file=sys.stderr)
            if isinstance(action, dict):
                print(json.dumps(action), flush=True)
                break
            command = {"torque": action[out_order].tolist()}
            print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)
    finally:
        navigation.close()


if __name__ == "__main__":
    run()
