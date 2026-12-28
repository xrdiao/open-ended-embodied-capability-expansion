"""Read the panel drawing and operate the requested Panda pushbutton."""

import json
import math
from pathlib import Path
import sys

import numpy as np


PANEL_ORIGIN = np.array([0.44, 0.0])
ALIGN_HEIGHT = 0.275
PRESS_START = 0.246
# The fingertip extends about 112 mm below the hand reference when vertical.
# These limits leave clearance above the 90 mm panel even without a trigger.
PRESS_LIMIT = 0.220
MIN_PRESS_HEIGHT = 0.216
LIFT_HEIGHT = 0.320
MAX_TILT_COSINE = math.cos(math.radians(4))

# Panda joint origins from the public Bullet/Franka model:
# bullet3/examples/pybullet/gym/pybullet_data/franka_panda/panda.urdf
# The hand reference point is 107 mm along joint seven's local Z axis.
JOINT_OFFSETS = np.array([
    [0, 0, 0.333], [0, 0, 0], [0, -0.316, 0], [0.0825, 0, 0],
    [-0.0825, 0.384, 0], [0, 0, 0], [0.088, 0, 0],
])
JOINT_TWISTS = [0, -1, 1, 1, -1, 1, 1]
ROOT_HALF = math.sqrt(0.5)
DOWN = np.array([
    [ROOT_HALF, ROOT_HALF, 0], [ROOT_HALF, -ROOT_HALF, 0], [0, 0, -1],
])
IK_DAMPING = np.diag([0.002**2] * 3 + [0.008**2] * 3)


def log(message):
    print(message, file=sys.stderr, flush=True)


def entities(path):
    """Yield the entity type and group values from an ASCII DXF drawing."""
    lines = path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
    groups = iter(zip(lines[::2], lines[1::2]))
    for code, value in groups:
        if code.strip() == "0" and value.strip() == "SECTION":
            tag, name = next(groups)
            if tag.strip() == "2" and name.strip() == "ENTITIES":
                break
    kind, fields = None, {}
    for code, value in groups:
        code = int(code)
        value = value.strip()
        if code == 0:
            if kind is not None:
                yield kind, fields
            if value == "ENDSEC":
                return
            kind, fields = value, {}
        else:
            fields[code] = value


def locate_button(path, order):
    circles = []
    labels = []
    for kind, fields in entities(path):
        if kind == "CIRCLE":
            circles.append((float(fields[10]), float(fields[20]), float(fields[40])))
        elif kind in ("TEXT", "MTEXT") and fields.get(1, "").casefold() == order.casefold():
            aligned = kind == "TEXT" and (int(fields.get(72, 0)) or int(fields.get(73, 0)))
            labels.append((float(fields[11 if aligned else 10]),
                           float(fields[21 if aligned else 20])))
    candidates = set()
    for lx, ly in labels:
        for x, y, radius in circles:
            if math.hypot(x - lx, y - ly) <= radius:
                candidates.add((x, y))
    if len(candidates) != 1:
        raise ValueError(f"Expected a unique circle for {order!r} in {path}")
    return PANEL_ORIGIN + np.array(candidates.pop()) / 1000


def forward(q):
    position = np.zeros(3)
    rotation = np.eye(3)
    origins = np.empty((7, 3))
    axes = np.empty((7, 3))
    for i, (angle, twist, offset) in enumerate(zip(q, JOINT_TWISTS, JOINT_OFFSETS)):
        position += rotation @ offset
        if twist:
            rotation = np.column_stack((rotation[:, 0], twist * rotation[:, 2],
                                        -twist * rotation[:, 1]))
        origins[i] = position
        axes[i] = rotation[:, 2]
        c, s = math.cos(angle), math.sin(angle)
        rotation = rotation @ ((c, -s, 0), (s, c, 0), (0, 0, 1))
    position += 0.107 * rotation[:, 2]
    return position, rotation, origins, axes


def inverse(position, seed, lower, upper):
    q = seed.copy()
    for _ in range(12):
        hand, rotation, origins, axes = forward(q)
        displacement = position - hand
        angular_error = 0.5 * np.cross(rotation.T, DOWN.T).sum(axis=0)
        if np.linalg.norm(displacement) < 0.000015 and np.linalg.norm(angular_error) < 0.00015:
            break
        jacobian = np.vstack((np.cross(axes, hand - origins).T, axes.T))
        error = np.concatenate((displacement, angular_error))
        delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + IK_DAMPING, error)
        q = np.clip(q + np.clip(delta, -0.09, 0.09), lower, upper)
    return q


def smoothstep(fraction):
    fraction = min(1.0, max(0.0, fraction))
    return fraction * fraction * (3 - 2 * fraction)


class Controller:
    def __init__(self, state):
        self.order = str(state["order"]).strip()
        self.xy = locate_button(Path("panel.dxf"), self.order)
        self.lower, self.upper = np.asarray(state["bounds"], dtype=float)[:7].T
        self.q_target = np.asarray(state["q"][:7], dtype=float)
        self.bias = np.zeros(3)
        self.initial_touch = set(state.get("touch", []))
        self.triggered = []
        self.phase = "align"
        self.started = float(state["t"])
        self.origin = np.asarray(state["hand"], dtype=float)
        self.next_log = 0
        self.reason = None
        log(f"order={self.order} center={self.xy.tolist()} initial_fk={forward(self.q_target)[0].tolist()}")

    def change_phase(self, phase, t, hand):
        self.phase, self.started, self.origin = phase, t, hand.copy()
        self.next_log = t
        log(f"t={t:.2f} phase={phase}")

    def retract(self, t, hand, reason):
        self.reason = reason
        self.change_phase("retract", t, hand)
        command_height = forward(self.q_target)[0][2]
        self.origin[2] = max(hand[2], command_height + 0.003)
        self.bias[2] = 0.0

    def report(self, height, lift_complete):
        return {"done": {"order": self.order, "target_xy": self.xy.tolist(),
                         "touch": self.triggered, "hand_z": float(height),
                         "released": bool(self.triggered) and lift_complete,
                         "status": self.reason if lift_complete else "lift_incomplete"}}

    def step(self, state):
        t = float(state["t"])
        hand = np.asarray(state["hand"], dtype=float)
        q = np.asarray(state["q"][:7], dtype=float)
        model_hand, rotation, _, _ = forward(q)
        vertical = rotation[2, 2] < -MAX_TILT_COSINE
        touch = [channel for channel in state.get("touch", []) if channel not in self.initial_touch]
        self.triggered.extend(channel for channel in touch if channel not in self.triggered)
        age = t - self.started
        xy_error = np.linalg.norm(hand[:2] - self.xy)
        closed = max(abs(value) for value in state["q"][7:9]) < 0.003
        if self.triggered and self.phase != "retract":
            self.retract(t, hand, "triggered")
        elif self.phase == "align" and age >= 3.5:
            if xy_error < 0.004 and abs(hand[2] - ALIGN_HEIGHT) < 0.005 and closed and vertical:
                self.change_phase("approach", t, hand)
            elif age >= 7.0:
                self.retract(t, hand, "alignment_failed")
        elif self.phase == "approach" and age >= 1.6:
            if xy_error < 0.004 and abs(hand[2] - PRESS_START) < 0.004 and closed and vertical:
                self.change_phase("press", t, hand)
            elif age >= 4.0:
                self.retract(t, hand, "approach_failed")
        elif self.phase == "press":
            if xy_error > 0.007 or not closed or not vertical or hand[2] < MIN_PRESS_HEIGHT:
                self.retract(t, hand, "press_clearance")
            elif age >= 6.0:
                self.retract(t, hand, "no_trigger")
        elif self.phase == "retract" and age >= 1.65:
            if len(self.triggered) > 1:
                self.reason = "multiple_channels"
            if hand[2] > 0.285 and np.max(np.abs(state["v"][:7])) < 0.10:
                return self.report(hand[2], lift_complete=True)
            if age > 8.0:
                return self.report(hand[2], lift_complete=False)

        age = t - self.started
        if self.phase == "align":
            goal = np.r_[self.xy, ALIGN_HEIGHT]
            target = self.origin + smoothstep(age / 3.0) * (goal - self.origin)
        elif self.phase == "approach":
            goal = np.r_[self.xy, PRESS_START]
            target = self.origin + smoothstep(age / 1.2) * (goal - self.origin)
        elif self.phase == "press":
            target = np.r_[self.xy, max(PRESS_LIMIT, PRESS_START - 0.010 * age)]
        else:
            goal = np.r_[self.origin[:2], max(LIFT_HEIGHT, self.origin[2])]
            target = self.origin + smoothstep(age / 1.3) * (goal - self.origin)

        error = target - hand
        integral_error = error.copy()
        if self.phase == "press":
            # Retain the learned gravity offset without integrating contact resistance.
            integral_error[2] = 0
        self.bias = np.clip(self.bias + 0.012 * integral_error, -0.010, 0.010)
        command = target + self.bias + np.clip(0.4 * error, -0.004, 0.004)
        if self.phase == "press":
            command[2] = max(command[2], PRESS_LIMIT)
        desired_q = inverse(command, self.q_target, self.lower, self.upper)
        self.q_target += np.clip(desired_q - self.q_target, -0.020, 0.020)
        if t >= self.next_log:
            self.next_log = t + 0.50
            log(f"t={t:.2f} {self.phase} hand={hand.round(5).tolist()} "
                f"target={target.round(5).tolist()} model_err={np.linalg.norm(model_hand-hand):.5f} "
                f"fingers={np.round(state['q'][7:9],4).tolist()} touch={touch}")
        return {"control": [*self.q_target.tolist(), 0.0]}


def main():
    controller = None
    for line in sys.stdin:
        state = json.loads(line)
        if controller is None:
            try:
                controller = Controller(state)
            except (ValueError, OSError, KeyError) as exc:
                log(str(exc))
                print(json.dumps({"done": {"status": "drawing_error"}}), flush=True)
                return
        command = controller.step(state)
        print(json.dumps(command, allow_nan=False), flush=True)
        if "done" in command:
            log(json.dumps(command["done"], allow_nan=False))
            return


if __name__ == "__main__":
    main()
