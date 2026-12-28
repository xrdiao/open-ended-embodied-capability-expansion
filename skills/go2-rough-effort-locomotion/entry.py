"""Expose Go2 joint-target inference without owning the effort bridge."""

from hashlib import sha256

import numpy as np

from robot_runtime import Result, RobotContext
from robot_runtime.adapter_support import module, resource

GRAPH = "a2a7a5a3ba44a52719f741cda8d7ceb2e44a41c9032cde921133be901ae4c41b"
WEIGHTS = "48c2e1ea4fb3cad2acc36ce2989cea9ac674c1ccd1e93544611860a673237e3e"


class GaitTargets:
    def __init__(self, policy, epoch):
        self.policy = policy
        self.epoch = epoch
        self.last_stamp = -1

    def step(self, observation):
        stamp = observation["stamp_ns"]
        if (observation["epoch"] != self.epoch or type(stamp) is not int
                or stamp <= self.last_stamp):
            raise ValueError("Go2 gait requires the same epoch and increasing source stamps")
        fields = {"pos": (3,), "rot": (3, 3), "v": (3,), "omega": (3,), "q": (12,), "dq": (12,)}
        state = {key: np.asarray(observation[key], dtype=float) for key in fields}
        if any(x.shape != fields[key] or not np.isfinite(x).all() for key, x in state.items()):
            raise ValueError("Invalid Go2 state shape or values")
        command = np.asarray(observation["command"], dtype=float)
        height = float(observation["support_height_m"])
        if command.shape != (3,) or not np.isfinite(command).all() or not np.isfinite(height):
            raise ValueError("Expected a finite body velocity request and observed support elevation")
        target = self.policy.target(state, command, lambda xy: np.full(len(xy), height))
        self.last_stamp = stamp
        return Result("effective", {"stamp_ns": stamp, "joint_targets_rad": target.tolist()})

    def close(self):
        self.policy = None


def open_targets(session, goal, inputs, params):
    """Bind one policy instance to one observed flat-support epoch."""
    if isinstance(session, RobotContext):
        session = session.capabilities()
    epoch = goal["epoch"]
    if not isinstance(epoch, str) or not epoch:
        raise ValueError("Expected a nonempty observation epoch")
    graph = resource(session, inputs["graph_path"])
    weights = resource(session, graph.parent / "policy.onnx.data")
    if sha256(graph.read_bytes()).hexdigest() != GRAPH or sha256(weights.read_bytes()).hexdigest() != WEIGHTS:
        raise ValueError("Go2 rough graph or tensor digest mismatch")
    policy = module(session, "go2-rough-effort-locomotion", "policy.py")
    return GaitTargets(policy.Go2RoughPolicy(graph), epoch)
