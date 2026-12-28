"""Record native simulator reset and private trajectories without changing controls."""
import argparse
from collections import deque
import json
import os
from pathlib import Path
import signal
import sys
import time

import mujoco as mj
import numpy as np
from PIL import Image

from cases import PROJECT, SCOUT, sha, write_json

ROS_DOMAIN = 151
SDK_DOMAIN = 152
FRAMES = {"T03": ("supervisor_overhead", 480, 480),
          "Q03": ("front_rgbd", 640, 480), "H07": ("head", 320, 240)}


def state(data):
    return {name: getattr(data, name).tolist()
            for name in ("qpos", "qvel", "act", "ctrl", "qacc_warmstart")}


def capture(task, plant, output, enabled=None):
    values = state(plant.d)
    values.update(physics_step_s=float(plant.m.opt.timestep), time_s=float(plant.d.time))
    if enabled is not None:
        values["initial_drive_enabled"] = enabled
    if hasattr(plant, "mode"):
        values["mode"] = plant.mode
    if hasattr(plant, "phase"):
        values["phase"] = plant.phase
    write_json(output / "initial-state.json", values)
    camera, width, height = FRAMES[task]
    with mj.Renderer(plant.m, height=height, width=width) as renderer:
        renderer.update_scene(plant.d, camera=camera)
        Image.fromarray(renderer.render()).save(output / "initial-frame.png")
    write_json(output / "initial-receipt.json", {
        "camera": camera, "pixels": [width, height], "frame_role": "supervisor overhead" if task == "T03" else "onboard RGB at reset",
        "state_sha256": sha(output / "initial-state.json"), "frame_sha256": sha(output / "initial-frame.png"),
    })


class Recorder:
    def __init__(self, task, output, case_dir, capture_only):
        self.task, self.output, self.case_dir = task, output, case_dir
        self.metadata = json.loads((case_dir / "case.json").read_text())
        self.settings = json.loads((case_dir / "predicate.json").read_text())
        self.capture_only = capture_only
        self.sim_model = case_dir / "model.xml"
        self.seconds = self.metadata["budget"]["sim_seconds"]
        self.visits = {}
        self.return_tail = deque(maxlen=100)
        self.next_sample = 0.0
        self.file = None

    def start(self, plant, enabled=None):
        capture(self.task, plant, self.output, enabled)
        if not self.capture_only:
            file = self.output / "trajectory.jsonl"
            self.file = file.open("x", buffering=1)
            self.step(plant, True)

    def wait_for_controller(self):
        deadline = time.monotonic() + 90
        while not (self.output / '.start').exists():
            if time.monotonic() >= deadline:
                raise TimeoutError('No controller attached to the ready simulator')
            time.sleep(.01)

    def step(self, plant, force=False):
        d = plant.d
        if self.task == "T03" and not force:
            x, y = d.body("base_link").xpos[:2]
            lo, hi = self.settings["visit_x_m"]
            for number, center in enumerate(self.settings["centerlines_y_m"], 1):
                if lo <= x <= hi and abs(y - center) <= self.settings["visit_y_tolerance_m"]:
                    self.visits.setdefault(number, float(d.time))
            at_duty = np.linalg.norm([x, y] - np.asarray(self.settings["duty_xy_m"])) <= self.settings["return_radius_m"]
            stationary = np.linalg.norm(d.qvel[:2]) <= self.settings["return_speed_m_s"]
            self.return_tail.append(bool(at_duty and stationary))
        if self.file and (force or d.time + 1e-8 >= self.next_sample):
            row = {"time_s": float(d.time), **state(d)}
            for field in ("mode", "phase", "enabled", "cmd", "requested", "goal"):
                value = getattr(plant, field, None)
                if isinstance(value, np.ndarray):
                    value = value.tolist()
                if value is not None:
                    row[field] = value
            self.file.write(json.dumps(row, separators=(",", ":")) + "\n")
            self.next_sample = d.time + .1

    def finish(self, plant):
        if self.file:
            self.step(plant, True)
            self.file.close()
            write_json(self.output / "terminal-state.json", {
                "time_s": float(plant.d.time), **state(plant.d),
            })
        if self.task == "T03" and not self.capture_only:
            write_json(self.output / "warehouse-evidence.json", {
                "visits": self.visits, "time_s": float(plant.d.time),
                "returned": (len(self.return_tail) == self.return_tail.maxlen and all(self.return_tail)
                             and len(self.visits) == len(self.settings["centerlines_y_m"])),
                "drive_commands_accepted": plant.accepted, "drive_commands_rejected": plant.rejected,
            })


def run_burger(rec):
    sys.path.insert(0, str(PROJECT / "robots/portfolio"))
    import rclpy
    from wheel_server import Wheels
    from rclpy.signals import SignalHandlerOptions

    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    class ObservedWheels(Wheels):
        def tick(self):
            super().tick()
            rec.step(self)

    node = ObservedWheels("turtlebot3_burger", None, str(rec.sim_model))
    node.enabled = rec.settings["initial_drive_enabled"]
    try:
        rec.start(node, node.enabled)
        if not rec.capture_only:
            print("CORE8_BURGER_READY", flush=True)
            rec.wait_for_controller()
            while not stop and node.d.time < rec.seconds:
                rclpy.spin_once(node, timeout_sec=.10)
    finally:
        rec.finish(node)
        node.destroy_node()
        rclpy.shutdown()


def hook_native_plant(native, rec):
    cls = native.Plant

    class ObservedPlant(cls):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            rec.start(self)
            self.awaiting_controller = not rec.capture_only

        def step(self, *args, **kwargs):
            if self.awaiting_controller:
                rec.wait_for_controller()
                self.awaiting_controller = False
            super().step(*args, **kwargs)
            rec.step(self)

    native.Plant = ObservedPlant
    return ObservedPlant


def run_go2(rec):
    sys.path.insert(0, str(PROJECT / "infrastructure/go2_edu_sim"))
    import bridge as native

    cls = hook_native_plant(native, rec)
    if rec.capture_only:
        cls(mj.MjModel.from_xml_path(str(rec.sim_model)), native.RECORD / "assets/go2_policy.onnx",
            rec.metadata["seed"])
        return
    sys.argv = [sys.argv[0], "--domain", str(SDK_DOMAIN), "--model", str(rec.sim_model),
                "--receipt", str(rec.output / "sdk_receipt.json"), "--seconds", str(rec.seconds),
                "--seed", str(rec.metadata["seed"])]
    run_native(native, cls, rec)


def run_g1(rec):
    sys.path.insert(0, str(SCOUT / "infrastructure"))
    import run_g1 as native

    cls = hook_native_plant(native, rec)
    if rec.capture_only:
        cls(rec.sim_model, hands=True)
        return
    sys.argv = [sys.argv[0], "--model", str(rec.sim_model), "--record-dir", str(rec.output),
                "--run-seconds", str(rec.seconds), "--sdk-domain", str(SDK_DOMAIN), "--hands",
                "--evaluation-manifest", str(rec.case_dir / "predicate.json")]
    run_native(native, cls, rec)


def run_native(native, cls, rec):
    def remember(*args, **kwargs):
        nonlocal instance
        instance = cls(*args, **kwargs)
        return instance

    instance = None
    native.Plant = remember
    try:
        native.main()
    finally:
        if instance is not None:
            rec.finish(instance)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("case_dir", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--capture-only", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    meta = json.loads((args.case_dir / "case.json").read_text())
    os.environ["ROS_DOMAIN_ID"] = str(ROS_DOMAIN)
    rec = Recorder(meta["task"], args.output, args.case_dir, args.capture_only)
    {"T03": run_burger, "Q03": run_go2, "H07": run_g1}[rec.task](rec)
