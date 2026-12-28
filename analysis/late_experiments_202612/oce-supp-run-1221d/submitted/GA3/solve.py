"""Run the G1 stair policy from the simulator's pose and step geometry."""

import json
import math
import os
import sys
from pathlib import Path

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np


TARGET_X = 3.82
FORWARD_SPEED = 0.5
HOLD_SECONDS = 1.25
DEPTH_AGES = np.arange(35, -1, -5)


def quaternion_rotation(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y)],
        [2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x)],
        [2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y)],
    ])


def rot_x(x):
    c, s = math.cos(x), math.sin(x)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(x):
    c, s = math.cos(x), math.sin(x)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(x):
    c, s = math.cos(x), math.sin(x)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class StairCamera:
    """Reconstruct the policy's optical depth history from the stair profile."""

    def __init__(self, terrain, camera):
        self.treads = []
        for i, (start, height) in enumerate(terrain):
            end = terrain[i + 1][0] if i + 1 < len(terrain) else 9.0
            previous_height = terrain[i - 1][1] if i else 0.0
            self.treads.append((start, end, previous_height, height))
        self.offset = camera["offset_pos"]
        self.mount = quaternion_rotation(camera["offset_rot"])
        # The training crop keeps the lower half and the middle 32 columns.
        row, col = np.mgrid[18:36, 16:48]
        self.rays = np.stack([
            np.ones_like(col),
            -(col + 0.5 - 32) * camera["horizontal_aperture"] / 64,
            -(row + 0.5 - 18) * camera["vertical_aperture"] / 36,
        ], axis=-1).reshape(-1, 3)
        k = np.exp(-0.5 * np.arange(-1, 2)**2)
        self.kernel = np.outer(k, k) / k.sum()**2
        self.max_optical = camera["max_distance"] / np.linalg.norm(self.rays, axis=1)
        self.history = np.empty((36, 18, 32), dtype=np.float32)
        self.frame = 0

    def capture(self, position, base, waist_angles):
        yaw, roll, pitch = waist_angles
        waist_yaw = base @ rot_z(yaw)
        waist_roll = waist_yaw @ rot_x(roll)
        torso = waist_roll @ rot_y(pitch)
        origin = (position + waist_yaw @ [-0.0039635, 0, 0.035]
                  + waist_roll[:, 2] * 0.019 + torso @ self.offset)
        dx, dy, dz = (self.rays @ (torso @ self.mount).T).T
        with np.errstate(divide="ignore", invalid="ignore"):
            depth = np.where(dz < 0, -origin[2] / dz, np.inf)
            for start, end, low, high in self.treads:
                # Keep the nearest intersection with the tread or the riser.
                dist = (high - origin[2]) / dz
                x, y = origin[0] + dist * dx, origin[1] + dist * dy
                hit = (dist > 0) & (dz < 0) & (x >= start) & (x <= end) & (abs(y) <= 2)
                depth = np.minimum(depth, np.where(hit, dist, np.inf))
                dist = (start - origin[0]) / dx
                y, z = origin[1] + dist * dy, origin[2] + dist * dz
                hit = (dist > 0) & (abs(y) <= 2) & (z >= low) & (z <= high)
                depth = np.minimum(depth, np.where(hit, dist, np.inf))
        depth = np.where(depth > self.max_optical, 2.5, depth)
        image = np.clip(depth.reshape(18, 32), 0, 2.5) / 2.5
        pixels = np.lib.stride_tricks.sliding_window_view(np.pad(image, 1, mode="reflect"), (3, 3))
        image = np.rint(255 * (pixels * self.kernel).sum(axis=(2, 3))) / 255
        if not self.frame:
            self.history[:] = image
        self.history[self.frame % len(self.history)] = image
        self.frame += 1
        return self.history[(self.frame - 1 - DEPTH_AGES) % len(self.history)]


def assets_path():
    directory = Path(__file__).resolve().parent / "extra"
    return directory if directory.is_dir() else Path("/extra")


class Controller:
    def __init__(self, initial):
        directory = assets_path()
        if str(directory) not in sys.path:
            sys.path.insert(0, str(directory))
        import onnxruntime as ort

        cfg = json.loads((directory / "manifest.json").read_text())
        robot_joints = {name: i for i, name in enumerate(initial["joints"])}
        self.joint_indices = np.array([robot_joints[name] for name in cfg["joint_names"]])
        self.torque_indices = np.argsort(self.joint_indices)
        self.q0 = np.array(cfg["default_joint_pos"])
        # Torque is held for 20 ms. Lower gains compensate for the slower
        # feedback loop compared with the policy's original motor controller.
        self.kp = 0.90 * np.array(cfg["actuators"]["kp"])
        self.kd = 0.45 * np.array(cfg["actuators"]["kd"])
        self.scale = np.array(cfg["action_scale"])
        self.bounds = np.array(initial["bounds"]).T
        self.top = initial["terrain"][-1][1]
        self.camera = StairCamera(initial["terrain"], cfg["camera"])
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        opts.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(directory / "policy.onnx"), sess_options=opts,
            providers=["CPUExecutionProvider"],
        )
        self.memory = {
            name: np.zeros(cfg["inputs"][name], dtype=np.float32)
            for name in ("estimator_h_in", "estimator_c_in", "recurrent_h_in")
        }
        self.action = np.zeros(29)
        self.cmd = np.zeros(3)
        self.stable_since = None

    def update(self, state):
        t = state["t"]
        q, v = np.array(state["q"]), np.array(state["v"])
        x, y, z = q[:3]
        base = quaternion_rotation(q[3:7])
        yaw = math.atan2(base[1, 0], base[0, 0])
        vx = min(FORWARD_SPEED, max(0., (TARGET_X - x) * 1.5))
        if x > TARGET_X - 0.12:
            vx = 0.
        if vx:
            cmd = np.array([vx, 0., np.clip(-1.8*y - 1.6*yaw, -0.65, 0.65)])
        else:
            cmd = np.zeros(3)
        self.cmd += np.clip(cmd - self.cmd, -0.032, 0.032)
        pose, rates = q[7:][self.joint_indices], v[6:][self.joint_indices]
        obs = np.concatenate([v[3:6], -base[2], self.cmd, pose - self.q0, rates, self.action])
        depth = self.camera.capture(q[:3], base, pose[12:15])
        action, estimator_h, estimator_c, recurrent_h = self.session.run(None, {
            "obs": obs.astype(np.float32)[None],
            "depth": depth[None],
            **self.memory,
        })
        self.memory.update(
            estimator_h_in=estimator_h, estimator_c_in=estimator_c, recurrent_h_in=recurrent_h,
        )
        self.action = action[0]
        target = self.q0 + self.scale * self.action
        torque = self.kp * (target - pose) - self.kd * rates
        torque = np.clip(torque[self.torque_indices], *self.bounds)
        stable = (
            x >= 3.4 and abs(y) < 0.75 and z > self.top + 0.64
            and base[2, 2] > 0.96 and np.linalg.norm(v[:3]) < 0.085
            and np.linalg.norm(v[3:6]) < 0.20 and np.max(np.abs(rates[:12])) < 0.35
            and not np.any(self.cmd)
        )
        if not stable:
            self.stable_since = None
        elif self.stable_since is None:
            self.stable_since = t
        if round(t * 50) % 30 == 0:
            print(f"{t:.2f}s  xyz=({x:.3f}, {y:.3f}, {z:.3f})  "
                  f"speed={np.linalg.norm(v[:3]):.3f}", file=sys.stderr)
        if self.stable_since is not None and t - self.stable_since >= HOLD_SECONDS:
            duration = round(t - self.stable_since, 3)
            print(f"Standing confirmed for {duration:.2f}s", file=sys.stderr)
            return {"done": {"x": x, "y": y, "z": z, "stable_seconds": duration}}
        if base[2, 2] < 0.55 or z < 0.42 or t > 35:
            return {"done": {"x": x, "y": y, "z": z, "stable_seconds": 0}}
        return {"torque": torque.tolist()}


def main():
    line = sys.stdin.readline()
    if not line:
        return
    state = json.loads(line)
    controller = Controller(state)
    while True:
        command = controller.update(state)
        print(json.dumps(command), flush=True)
        if "done" in command:
            break
        line = sys.stdin.readline()
        if not line:
            break
        state = json.loads(line)


if __name__ == "__main__":
    main()
