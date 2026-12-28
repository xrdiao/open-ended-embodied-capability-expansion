"""Terrain-aware Unitree G1 walking controller.

The Watch Your Step browser export provides the actor and foothold predictor.
The stair description supplies the elevation map. A local Unitree MuJoCo model
checks candidate gains and walking speeds before the robot starts a climb.
"""
from copy import copy
import json
import math
import os
from pathlib import Path
import sys
import time

# Small matrix-vector products run faster and more predictably on one thread.
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
import numpy as np


POLICY_ORDER = np.array([
    0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10, 16, 23,
    5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
])
JOINT_NAMES = [
    f"{side}_{joint}_joint"
    for side in ("left", "right")
    for joint in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
] + ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"] + [
    f"{side}_{joint}_joint"
    for side in ("left", "right")
    for joint in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                  "wrist_roll", "wrist_pitch", "wrist_yaw")
]
REST = np.array(
    [-0.18, 0, 0, 0.40, -0.22, 0] * 2 + [0, 0, 0] +
    [0.2, 0.2, 0, 0.6, 0, 0, 0] + [0.2, -0.2, 0, 0.6, 0, 0, 0],
)
KP = np.array(
    [40.18, 99.10, 40.18, 99.10, 28.50, 28.50] * 2 + [40.18, 28.50, 28.50] +
    [14.25] * 5 + [16.78] * 2 + [14.25] * 5 + [16.78] * 2,
)
KD = np.array(
    [2.56, 6.31, 2.56, 6.31, 1.81, 1.81] * 2 + [2.56, 1.81, 1.81] +
    [0.907] * 5 + [1.068] * 2 + [0.907] * 5 + [1.068] * 2,
)
INERTIA = np.array(
    [0.056, 0.093, 0.019, 0.041, 0.012, 0.010] * 2 + [0.054, 0.135, 0.044] +
    [0.053, 0.084, 0.013, 0.019, 0.010, 0.012, 0.011] * 2,
)
PATCH_OFFSETS = np.arange(-3, 4)
ASSETS = Path("/extra")
if not (ASSETS / "fpm_policy.json").is_file():
    ASSETS = Path(__file__).resolve().parent / "extra"
sys.path.insert(0, str(ASSETS))
from local_physics import G1Physics, GaitPlanner


def load_networks():
    specs = json.loads((ASSETS / "fpm_policy.json").read_text())
    blob = (ASSETS / "fpm_policy.bin").read_bytes()
    return Network(specs["fpm"], blob), Network(specs["policy"], blob)


class Network:
    def __init__(self, spec, blob):
        self.layers = spec["layers"]
        self.weights = {}
        for name, tensor in spec["tensors"].items():
            self.weights[name] = np.frombuffer(
                blob, dtype="<f2" if tensor["dtype"] == "f16" else "<f4",
                offset=tensor["offset"], count=math.prod(tensor["shape"]),
            ).astype(np.float32).reshape(tensor["shape"])

    def __call__(self, value):
        x = np.asarray(value, dtype=np.float32)
        tensors = self.weights
        for layer in self.layers:
            operation = layer["op"]
            if operation == "gemm":
                x = tensors[layer["w"]] @ x + tensors[layer["b"]]
            elif operation == "elu":
                negative = x < 0
                x[negative] = np.expm1(x[negative])
            elif operation == "norm":
                x = (x - tensors[layer["mean"]]) / tensors[layer["std"]]
            elif operation == "layernorm":
                centered = x - x.mean()
                x = (centered / np.sqrt((centered * centered).mean() + layer["eps"])
                     * tensors[layer["w"]] + tensors[layer["b"]])
            elif operation == "leakyrelu":
                x[x < 0] *= layer["alpha"]
            else:
                raise ValueError(f"Unsupported policy layer {operation}")
        return x


def rotation_matrix(quat):
    w, x, y, z = quat
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y)],
        [2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x)],
        [2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y)],
    ])


class StairController:
    def __init__(self, initial, networks, speed=0.57, kp_ratio=0.86, kd_limit=0.72,
                 scan_height=0.054, startup=0.55,
                 qd_alpha=1.0, action_alpha=1.0, knee_ratio=1.0, ankle_ratio=1.0,
                 scan_ahead=0.0):
        names = initial["joints"]
        self.state_order = np.array([names.index(name) for name in JOINT_NAMES])
        self.motor_order = np.argsort(self.state_order)
        self.lower, self.upper = np.asarray(initial["bounds"], dtype=float).T
        self.risers, self.heights = np.asarray(initial["terrain"], dtype=float).T
        self.heights = np.r_[0.0, self.heights]
        self.foothold, self.actor = networks
        self.prev_action = np.zeros(len(names), dtype=np.float32)
        self.steady_since = None
        self.stopped = False
        self.speed = speed
        self.kp = KP * kp_ratio
        # The device holds torque for 20 ms. Limit damping on the lighter joints.
        self.kd = np.minimum(KD, kd_limit * INERTIA / 0.02)
        self.scan_height = scan_height
        self.startup = startup
        self.brake_x = max(3.76, self.risers[-1] + 0.60)
        self.qd_alpha = qd_alpha
        self.action_alpha = action_alpha
        self.observed_joint_v = np.zeros(len(names))
        self.damped_joint_v = np.zeros(len(names))
        self.kp[[3, 9]] *= knee_ratio
        self.kp[[4, 5, 10, 11]] *= ankle_ratio
        self.scan_ahead = scan_ahead

    def copy_for_forecast(self):
        controller = copy(self)
        controller.prev_action = self.prev_action.copy()
        controller.observed_joint_v = self.observed_joint_v.copy()
        controller.damped_joint_v = self.damped_joint_v.copy()
        return controller

    def scan(self, xyz, yaw, predicted):
        cosine, sine = math.cos(yaw), math.sin(yaw)
        anchors = np.rint((predicted.reshape(2, 2) + [0.8, 0.5]) / 0.05).astype(int)
        xs = np.clip(anchors[:, :1] + PATCH_OFFSETS, 0, 32) * 0.05 - 0.8
        ys = np.clip(anchors[:, 1:] + PATCH_OFFSETS, 0, 20) * 0.05 - 0.5
        wx = xyz[0] + self.scan_ahead + cosine * xs[:, :, None] - sine * ys[:, None, :]
        wy = xyz[1] + sine * xs[:, :, None] + cosine * ys[:, None, :]
        heights = self.heights[np.searchsorted(self.risers, wx, side="right")]
        heights = np.where((np.abs(wy) <= 2.0) & (wx <= 9.0), heights, 0.0)
        readings = np.clip(xyz[2] + self.scan_height - 0.5 - heights, -1, 1)
        return np.concatenate((predicted.reshape(2, 2), readings.reshape(2, 49)), axis=1).ravel()

    def step(self, t, q, v, grounded=True):
        x, y, z = q[:3]
        rot = rotation_matrix(q[3:7])
        yaw = math.atan2(rot[1, 0], rot[0, 0])
        tilt = math.acos(float(np.clip(rot[2, 2], -1, 1)))
        if x >= self.brake_x and abs(y) < 0.60:
            self.stopped = True
        if self.stopped and (x < 3.49 or abs(y) > 0.65):
            self.stopped = False

        standing = (self.stopped and grounded and x >= 3.4 and abs(y) <= 0.75
                    and z >= self.heights[-1] + 0.65 and tilt < 0.22
                    and np.linalg.norm(v[:2]) < 0.09 and abs(v[2]) < 0.09
                    and np.linalg.norm(v[3:6]) < 0.30
                    and np.max(np.abs(v[6:])) < 0.65)
        if standing:
            if self.steady_since is None:
                self.steady_since = t
            if t - self.steady_since >= 1.4:
                return {"done": {"position": q[:3].tolist(),
                                 "stable_seconds": round(t - self.steady_since, 3)}}
        else:
            self.steady_since = None

        if self.stopped:
            command = np.zeros(3)
        else:
            forward = self.speed * np.clip(t / self.startup, 0.0, 1.0)
            forward = min(forward, max(0.22, 1.4 * (self.brake_x - x)))
            lateral = np.clip(-1.05 * y - 0.18 * v[1], -0.35, 0.35)
            c, s = math.cos(yaw), math.sin(yaw)
            command = np.array([c*forward + s*lateral, -s*forward + c*lateral,
                                np.clip(-1.25 * yaw, -0.8, 0.8)])

        joint_q = q[7:][self.state_order]
        joint_v = v[6:][self.state_order]
        self.observed_joint_v += self.qd_alpha * (joint_v - self.observed_joint_v)
        self.damped_joint_v += joint_v - self.damped_joint_v
        proprio = np.concatenate((
            rot.T @ v[:3], v[3:6], -rot[2], command,
            (joint_q - REST)[POLICY_ORDER], self.observed_joint_v[POLICY_ORDER],
        ))
        feet = self.foothold(proprio)
        observation = proprio.copy()
        observation[3:6] *= 0.2
        observation[41:] *= 0.05
        scan = self.scan(q[:3], yaw + joint_q[12], feet)
        action = self.actor(np.r_[observation, np.clip(self.prev_action, -10, 10), scan])
        self.prev_action += self.action_alpha * (action - self.prev_action)
        target = REST.copy()
        target[POLICY_ORDER] += 0.25 * self.prev_action
        torque = self.kp * (target - joint_q) - self.kd * self.damped_joint_v
        return {"torque": np.clip(torque[self.motor_order], self.lower, self.upper)}


GAIT_PARAMETERS = {
    "kp_ratio": 0.717079662599407,
    "kd_limit": 0.6910579908325807,
    "qd_alpha": 0.8667598683746819,
    "action_alpha": 0.48012988540595547,
    "knee_ratio": 0.8845717292817811,
    "ankle_ratio": 0.7493125943870378,
    "startup": 0.7448316956361871,
    "scan_height": 0.0019107224494682926,
    "speed": 0.5980000882589352,
    "scan_ahead": 0.045263813665467195,
}


def send(result):
    if "torque" in result:
        result = {"torque": result["torque"].tolist()}
    print(json.dumps(result, separators=(",", ":")), flush=True)


def forecast_standby(physics, standby, initial, q, v, t, steps):
    # Replicate a short stretch of standing so searches can run while time advances.
    holding = standby.copy_for_forecast()
    holding.state_order = np.arange(len(JOINT_NAMES))
    holding.motor_order = holding.state_order
    holding.lower, holding.upper = np.asarray(initial["bounds"]).T
    if physics.reset(q, v) & 12:
        return None
    for step in range(steps):
        result = holding.step(round(t + step / 50, 8), physics.q, physics.v)
        contact = physics.step(result["torque"])
        if contact & 12:
            return None
    return physics.q.copy(), physics.v.copy()


def main():
    first_line = sys.stdin.readline()
    if not first_line:
        return
    initial = json.loads(first_line)
    networks = load_networks()
    order = [initial["joints"].index(name) for name in JOINT_NAMES]
    physics = None
    planner = None
    controller = None
    standby = StairController(initial, networks, **{**GAIT_PARAMETERS, "speed": 0.0})
    walk_start = initial["t"]
    planning_start = time.monotonic()
    launch_frame = 0
    params = None
    try:
        physics = G1Physics(ASSETS / "physics", initial["terrain"])
        model_initial = {
            **initial,
            "joints": JOINT_NAMES,
            "bounds": [initial["bounds"][i] for i in order],
        }
        planner = GaitPlanner(
            physics, lambda p: StairController(model_initial, networks, **p),
            GAIT_PARAMETERS, ASSETS / "gait_bank.json",
        )
    except (OSError, RuntimeError, ValueError) as error:
        print(f"Local model unavailable: {error}", file=sys.stderr)
        controller = StairController(initial, networks, **GAIT_PARAMETERS)

    state = initial
    for index in range(9001):
        t = state["t"]
        q, v = np.asarray(state["q"]), np.asarray(state["v"])
        if controller is None or (physics is not None and controller.stopped):
            model_q = np.r_[q[:7], q[7:][order]]
            model_v = np.r_[v[:6], v[6:][order]]

        if controller is None:
            if index == 0:
                deadline = time.monotonic() + 1.35
                for candidate in [GAIT_PARAMETERS, *planner.bank[:8]]:
                    if planner.check(candidate, model_q, model_v, deadline):
                        params = candidate
                        break
                    if time.monotonic() >= deadline:
                        break
            elif index == launch_frame:
                params = planner.poll(0.50)
                if params is not None:
                    q_error = np.max(np.abs(model_q - planner.anchor_q))
                    v_error = np.max(np.abs(model_v - planner.anchor_v))
                    if q_error > 0.00003 or v_error > 0.001:
                        if not planner.check(params, model_q, model_v, time.monotonic() + 0.65):
                            params = None

            if params is not None and index == launch_frame:
                controller = StairController(initial, networks, **params)
                walk_start = t
                print(f"Selected a locally verified gait at t={t:.2f} s", file=sys.stderr)
                planner.close()
            elif time.monotonic() - planning_start > 35.0:
                print("No locally verified climb found in the search budget", file=sys.stderr)
                send({"done": {"position": q[:3].tolist(), "stable_seconds": 0}})
                break
            elif index == launch_frame:
                launch_frame = index + 10
                target = forecast_standby(physics, standby, model_initial, model_q, model_v, t, 10)
                if target is None:
                    print("Standing preview encountered a ground contact outside the feet", file=sys.stderr)
                    send({"done": {"position": q[:3].tolist(), "stable_seconds": 0}})
                    break
                planner.begin(*target)
                params = planner.poll(0.52)
            else:
                params = planner.poll(0.52)

        if controller is None:
            result = standby.step(t, q, v)
        else:
            grounded = True
            if physics is not None and controller.stopped:
                grounded = physics.reset(model_q, model_v) == 3
            result = controller.step(round(t - walk_start, 8), q, v, grounded)

        if index % 50 == 0:
            print(f"{t:.2f} q={np.round(q[:3], 3)} v={np.round(v[:3], 3)}", file=sys.stderr)
        if t - walk_start > 40.0:
            result = {"done": {"position": q[:3].tolist(), "stable_seconds": 0}}
        if "done" in result:
            print(json.dumps(result, separators=(",", ":")), file=sys.stderr)
        send(result)
        if "done" in result:
            break
        line = sys.stdin.readline()
        if not line:
            break
        state = json.loads(line)

    if planner is not None:
        planner.close()
    if physics is not None:
        physics.close()


if __name__ == "__main__":
    main()
