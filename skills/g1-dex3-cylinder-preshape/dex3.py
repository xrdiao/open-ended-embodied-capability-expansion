"""Object-size driven Dex3 preshape and an opposing-contact check."""
from dataclasses import dataclass
import math

import mujoco as mj
import numpy as np

from preshape import search

DIGITS = ("thumb_0", "thumb_1", "thumb_2", "index_0", "index_1", "middle_0", "middle_1")


class CylinderPreshape:
    def __init__(self, model_path, actuators):
        self.model_path = model_path
        self.actuators = actuators
        self.names = [a["name"] for a in actuators]
        if len(set(self.names)) != len(self.names):
            raise ValueError("Expected unique actuator names")
        model = mj.MjModel.from_xml_path(str(model_path))
        self.qpos = model.key("stand").qpos.copy()
        self.addresses = [int(model.joint(a.get("joint", a["name"])).qposadr[0]) for a in actuators]
        self.sides = tuple(side for side in ("left", "right") if all(
            f"{side}_hand_{digit}_joint" in self.names for digit in DIGITS))
        if not self.sides:
            raise ValueError("No complete named Dex3 hand on the public model")

    def candidates(self, positions, *, radius_m, height_m, side="auto", max_results=8):
        """Use current named joints and observed cylinder dimensions. Return wrist-local targets."""
        if side != "auto" and side not in self.sides:
            raise ValueError("Requested Dex3 hand is unavailable")
        if not isinstance(max_results, int) or max_results < 1:
            raise ValueError("max_results must be a positive integer")
        qpos = self.qpos.copy()
        try:
            measured = np.asarray([positions[name] for name in self.names], dtype=float)
        except KeyError as error:
            raise ValueError(f"Missing current joint position: {error.args[0]}") from error
        if measured.shape != (len(self.names),) or not np.isfinite(measured).all():
            raise ValueError("Expected finite named joint positions in radians")
        qpos[self.addresses] = measured
        accepted = []
        for hand in self.sides if side == "auto" else (side,):
            candidates = search(self.model_path, qpos, self.actuators, radius_m, height_m,
                                side=hand, max_results=80)
            for candidate in candidates:
                if candidate["opposition"] > -.45 or max(abs(x) for x in candidate["distances"]) > .006:
                    continue
                joints = [self.names[i] for i in candidate["ids"]]
                candidate["joint_targets"] = {
                    phase: {name: float(value) for name, value in zip(joints, candidate[phase], strict=True)}
                    for phase in ("opened", "close", "tight")
                }
                accepted.append(candidate)
        return sorted(accepted, key=lambda item: item["score"])[:max_results]


@dataclass(frozen=True)
class ContactResult:
    status: str
    thumb_n: float
    opposing_n: float
    continuous_s: float


class OpposingContact:
    """Check time-continuous thumb and expected opposing-finger feedback in one closure."""

    def __init__(self, candidate, *, min_force_n, dwell_s=.15, max_gap_s=.08):
        side = candidate["side"]
        contacts = candidate["contacts"]
        self.thumb = tuple(f"{side}_{name}" for name in contacts if name.startswith("thumb_"))
        self.other = tuple(f"{side}_{name}" for name in contacts if name.startswith(("index_", "middle_")))
        if not self.thumb or not self.other or not all(
                math.isfinite(v) and v > 0 for v in (min_force_n, dwell_s, max_gap_s)):
            raise ValueError("Expected opposing regions and positive finite contact thresholds")
        self.threshold = min_force_n
        self.dwell_s = dwell_s
        self.max_gap_s = max_gap_s
        self.last = self.since = None

    def update(self, stamp_s, force_by_name):
        if not math.isfinite(stamp_s) or self.last is not None and stamp_s <= self.last:
            self.since = None
            return ContactResult("feedback_unavailable", 0., 0., 0.)
        if self.last is not None and stamp_s - self.last > self.max_gap_s:
            self.since = None
        self.last = stamp_s
        try:
            thumb = [float(force_by_name[k]) for k in self.thumb]
            other = [float(force_by_name[k]) for k in self.other]
        except (KeyError, TypeError, ValueError):
            self.since = None
            return ContactResult("feedback_unavailable", 0., 0., 0.)
        if not all(math.isfinite(x) and x >= 0 for x in thumb + other):
            self.since = None
            return ContactResult("feedback_unavailable", 0., 0., 0.)
        thumb_n, opposing_n = max(thumb), max(other)
        if min(thumb_n, opposing_n) < self.threshold:
            self.since = None
            return ContactResult("reobserve_or_retry", thumb_n, opposing_n, 0.)
        if self.since is None:
            self.since = stamp_s
        duration = stamp_s - self.since
        status = "opposing_contact" if duration >= self.dwell_s else "sampling"
        return ContactResult(status, thumb_n, opposing_n, duration)
