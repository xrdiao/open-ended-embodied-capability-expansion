"""Press the button identified by the work order in an ASCII DXF panel drawing."""

import json
import math
import os
from pathlib import Path
import sys

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import numpy as np


DRAWING_ORIGIN = np.array([0.44, 0.0])
# Joint frames and fingertip pad dimensions from the MuJoCo Menagerie Panda.
OFFSETS = np.array([
    [0, 0, 0.333], [0, 0, 0], [0, -0.316, 0], [0.0825, 0, 0],
    [-0.0825, 0.384, 0], [0, 0, 0], [0.088, 0, 0],
])
QUARTER_TURNS = (0, -1, 1, 1, -1, 1, 1)
FINGERTIP_Z = 0.0584 + 0.053
FINGERTIP_RADIUS = math.hypot(0.0085, 0.0095)
FREE_TOP_Z = 0.121
TRIGGER_TIP_Z = FREE_TOP_Z - 0.006
PANEL_TOP_Z = 0.090
DOWNWARD = np.diag([1.0, -1.0, -1.0])


def drawing_entities(path):
    with path.open(encoding="utf-8-sig", errors="replace") as drawing:
        tags = ((int(code), value.strip()) for code, value in zip(drawing, drawing))
        for tag in tags:
            if tag == (2, "ENTITIES"):
                break
        kind, fields = None, {}
        for code, value in tags:
            if code == 0:
                if kind is not None:
                    yield kind, fields
                if value == "ENDSEC":
                    break
                kind, fields = value, {}
            else:
                fields.setdefault(code, value)


def button_geometry(path, order):
    circles = []
    labels = []
    for kind, fields in drawing_entities(path):
        if kind == "CIRCLE":
            circles.append((np.array([float(fields[10]), float(fields[20])]),
                            float(fields[40])))
        if kind == "TEXT" and fields.get(1, "").casefold() == order.casefold():
            labels.append(np.array([float(fields[10]), float(fields[20])]))
    if len(labels) != 1 or not circles:
        raise ValueError(f"Cannot locate button label {order!r}")
    center, radius = min(circles, key=lambda circle: np.linalg.norm(circle[0] - labels[0]))
    if np.linalg.norm(center - labels[0]) > radius:
        raise ValueError(f"Label {order!r} is outside the closest button")
    return DRAWING_ORIGIN + center / 1000, radius / 1000


def rotation_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def hand_pose(q):
    position = np.zeros(3)
    rotation = np.eye(3)
    origins = np.empty((7, 3))
    axes = np.empty((7, 3))
    for i, (angle, offset, turn) in enumerate(zip(q, OFFSETS, QUARTER_TURNS)):
        position += rotation @ offset
        if turn:
            rotation = np.column_stack((rotation[:, 0], turn * rotation[:, 2],
                                        -turn * rotation[:, 1]))
        origins[i] = position
        axes[i] = rotation[:, 2]
        rotation = rotation @ rotation_z(angle)
    position += 0.107 * rotation[:, 2]
    rotation = rotation @ rotation_z(-math.pi / 4)
    jacobian = np.vstack((np.cross(axes, position - origins).T, axes.T))
    return position, rotation, jacobian


def rotation_error(target, current):
    return 0.5 * np.cross(current.T, target.T).sum(axis=0)


def inverse_pose(target_position, target_rotation, guess, lower, upper):
    q = guess.copy()
    damping = np.diag([0.004 ** 2] * 3 + [0.008 ** 2] * 3)
    for _ in range(45):
        position, rotation, jacobian = hand_pose(q)
        offset = target_position - position
        tilt = rotation_error(target_rotation, rotation)
        if np.linalg.norm(offset) < 0.00002 and np.linalg.norm(tilt) < 0.0001:
            return q
        error = np.concatenate((offset, tilt))
        delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping, error)
        q = np.clip(q + delta / max(1.0, np.max(np.abs(delta)) / 0.15), lower, upper)
    raise ValueError(f"Unreachable hand position {target_position}")


def smooth(fraction):
    f = np.clip(fraction, 0.0, 1.0)
    return f * f * (3 - 2 * f)


class ButtonPress:
    def __init__(self, first, center, radius):
        self.order = str(first["order"])
        self.center = center
        self.radius = radius
        self.lower, self.upper = np.array(first["bounds"][:7]).T
        q = np.array(first["q"][:7])
        hand, orientation, _ = hand_pose(q)
        # Calibrate the reported reference point against the model on the first frame.
        self.reference = orientation.T @ (np.array(first["hand"]) - hand)
        yaw = math.atan2(orientation[1, 0], orientation[0, 0])
        self.rotation = rotation_z(yaw) @ DOWNWARD
        self.q_goal = q
        self.start = hand
        self.hover = np.r_[center, 0.285]
        self.approach = np.r_[center, FREE_TOP_Z + FINGERTIP_Z + 0.012]
        self.press_floor = TRIGGER_TIP_Z + FINGERTIP_Z - 0.004
        self.stage = "hover"
        self.started = float(first["t"])
        self.touched = []
        self.start_touches = list(first.get("touch", []))
        self.previous_goal = hand
        self.retract_from = None
        self.trigger_time = None
        self.minimum_tip = float("inf")
        self.failure = None
        print(f"order={self.order} center={center} hand={hand} reference={self.reference}",
              file=sys.stderr, flush=True)

    def switch(self, stage, t):
        self.stage, self.started = stage, t
        print(f"{t:.2f} {stage}", file=sys.stderr, flush=True)

    def begin_retract(self, t, failure=None):
        self.failure = failure
        self.retract_from = self.previous_goal.copy()
        self.switch("retract", t)

    def command(self, state):
        t = float(state["t"])
        q = np.array(state["q"][:7])
        _, rotation, _ = hand_pose(q)
        actual = np.array(state["hand"]) - rotation @ self.reference
        tip = actual + rotation[:, 2] * FINGERTIP_Z
        self.minimum_tip = min(self.minimum_tip, float(tip[2]))
        finger_opening = max(0.0, *state["q"][7:9])
        tip_offset = np.linalg.norm(tip[:2] - self.center)
        aligned = (finger_opening < 0.002 and rotation[2, 2] < -0.995
                   and tip_offset + finger_opening + FINGERTIP_RADIUS < self.radius)

        for channel in state.get("touch", []):
            if channel not in self.start_touches and channel not in self.touched:
                self.touched.append(channel)
                print(f"{t:.2f} touch={self.touched} tip={tip}", file=sys.stderr, flush=True)

        if self.stage != "retract" and self.touched:
            self.trigger_time = t
            failure = None if self.stage == "press" and aligned else "unexpected contact"
            self.begin_retract(t, failure)

        elapsed = t - self.started
        if self.stage == "hover" and elapsed >= 4.5 and aligned:
            self.switch("approach", t)
        elif self.stage == "hover" and elapsed >= 6.5:
            self.begin_retract(t, "could not align above the button")
        elif self.stage in ("approach", "press") and not aligned:
            self.begin_retract(t, "lost fingertip alignment")
        elif self.stage in ("approach", "press") and tip[2] < PANEL_TOP_Z + 0.018:
            self.begin_retract(t, "reached the minimum finger clearance")
        elif self.stage == "approach" and elapsed >= 2.0:
            self.switch("press", t)
        elif self.stage == "press" and elapsed >= 5.0:
            self.begin_retract(t, "button channel did not trigger")

        elapsed = t - self.started
        if self.stage == "hover":
            goal = self.start + smooth(elapsed / 4.0) * (self.hover - self.start)
        elif self.stage == "approach":
            goal = self.hover + smooth(elapsed / 1.5) * (self.approach - self.hover)
        elif self.stage == "press":
            goal = self.approach.copy()
            goal[2] = max(self.press_floor, self.approach[2] - 0.006 * elapsed)
        else:
            lift = self.retract_from.copy()
            lift[2] = max(0.285, self.retract_from[2])
            goal = self.retract_from + smooth(elapsed / 1.3) * (lift - self.retract_from)
            clear = state["hand"][2] > 0.24 and tip[2] > FREE_TOP_Z + 0.006
            if elapsed >= 1.6 and clear:
                pressed = self.failure is None and len(self.touched) == 1
                report = {
                    "button": self.order,
                    "touch": self.touched,
                    "pressed": pressed,
                    "released": bool(self.touched),
                    "trigger_t": self.trigger_time,
                    "hand_z": state["hand"][2],
                }
                if self.failure:
                    report["error"] = self.failure
                print(f"{t:.2f} {report} minimum_tip_z={self.minimum_tip:.5f}",
                      file=sys.stderr, flush=True)
                return {"done": report}

        if t - self.started > 4.0 and self.stage == "retract":
            print(f"{t:.2f} lift incomplete, hand={state['hand']}",
                  file=sys.stderr, flush=True)
            return {"done": {"button": self.order, "touch": self.touched,
                             "error": "hand did not reach the release height"}}
        self.q_goal = inverse_pose(goal, self.rotation, self.q_goal, self.lower, self.upper)
        self.previous_goal = goal
        return {"control": [*self.q_goal.tolist(), 0.0]}


def main():
    first = json.loads(sys.stdin.readline())
    order = str(first["order"])
    try:
        drawing = Path("panel.dxf")
        controller = ButtonPress(first, *button_geometry(drawing, order))
        state = first
        while True:
            command = controller.command(state)
            print(json.dumps(command, separators=(",", ":")), flush=True)
            if "done" in command:
                break
            line = sys.stdin.readline()
            if not line:
                break
            state = json.loads(line)
    except (OSError, ValueError, KeyError) as error:
        print(f"{type(error).__name__}: {error}; cwd={Path.cwd()}", file=sys.stderr)
        print(json.dumps({"done": {"button": order, "error": str(error)}}), flush=True)


if __name__ == "__main__":
    main()
