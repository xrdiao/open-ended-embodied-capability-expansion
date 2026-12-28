"""Shared physics, images, measured robot state and private scoring."""
import hashlib
import importlib.util
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
OPENRUA_ROOT = Path("/home/sysu/atest/oce-paper-20261212/baselines-20261215/upstream/OpenRUA")
CAMERAS = ("agentview", "robot0_eye_in_hand")
SIZE = 256
WARMUP_STEPS = 10
TASKS = {"libero_spatial": 220, "libero_object": 280}
NOOP = np.array([0, 0, 0, 0, 0, 0, -1], dtype=float)


def digest(array):
    data = np.ascontiguousarray(array)
    return hashlib.sha256(data.tobytes()).hexdigest()


def rotate(image):
    return np.ascontiguousarray(image[::-1, ::-1, :3])


def load_openrua_loader():
    source = OPENRUA_ROOT / "openrua/robot/sim/bridge/environments/libero.py"
    spec = importlib.util.spec_from_file_location("upstream_openrua_libero", source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.LiberoLoader()


class Scene:
    def __init__(self, suite, task_id, init_index, seed):
        self.loader = load_openrua_loader()
        self.env, self.context = self.loader.create(
            {"machine": {"cameras": {"resolution": [SIZE, SIZE]}, "controller": "OSC_POSE"}},
            suite,
            task_id,
        )
        try:
            self.env.seed(seed)
            initial = self.loader.init_state(self.context, init_index)
            self.init_file_state_sha256 = digest(initial)
            self.loader.reset(self.env, self.context, initial)
            self.fixed_state_vector = self.sim.get_state().flatten().copy()
            self.fixed_state_sha256 = digest(self.fixed_state_vector)
            self.env.robots[0].controller.use_delta = True
            for _ in range(WARMUP_STEPS):
                self.raw, _, _, _ = self.env.step(NOOP)
            self.start_state_vector = self.sim.get_state().flatten().copy()
            self.start_state_sha256 = digest(self.start_state_vector)
            self.language = self.context["language"].strip()
            self.budget = TASKS[suite]
            self.steps = 0
            self.success = self.loader.success(self.env)
        except Exception:
            self.close()
            raise

    @property
    def sim(self):
        return self.env.sim

    def images(self):
        return {name: rotate(self.raw[f"{name}_image"]) for name in CAMERAS}

    def state(self):
        from robosuite.utils.transform_utils import quat2axisangle
        position = self.raw["robot0_eef_pos"]
        quaternion = self.raw["robot0_eef_quat"]
        fingers = self.raw["robot0_gripper_qpos"]
        return np.concatenate((position, quat2axisangle(quaternion), fingers)).astype(np.float32)

    def step(self, action):
        action = np.asarray(action, dtype=float)
        if action.shape != (7,) or not np.isfinite(action).all():
            raise ValueError("Robot action must contain seven finite numbers.")
        if self.steps >= self.budget or self.success:
            raise RuntimeError("The private evaluator already closed this episode.")
        self.raw, _, _, _ = self.env.step(np.clip(action, -1, 1))
        self.steps += 1
        self.success = self.loader.success(self.env)

    def close(self):
        self.env.close()
