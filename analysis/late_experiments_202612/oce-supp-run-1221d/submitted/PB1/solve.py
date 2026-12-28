"""Execute a button work order using the scene drawing and Panda joint targets."""

import json
import math
from pathlib import Path
import sys

import numpy as np


# Fixed transform immediately before each joint's rotation about its local z.
JOINT_ORIGINS = (
    (0.0, 0.0, 0.333, 0),
    (0.0, 0.0, 0.0, -1),
    (0.0, -0.316, 0.0, 1),
    (0.0825, 0.0, 0.0, 1),
    (-0.0825, 0.384, 0.0, -1),
    (0.0, 0.0, 0.0, 1),
    (0.088, 0.0, 0.0, 1),
)
HAND_OFFSET = 0.107
ABOVE_BUTTON = 0.238
LOWEST_HAND = 0.220
MIN_MEASURED_HAND = 0.214
RELEASE_HEIGHT = 0.256
LIFT_HEIGHT = 0.300
DESCENT_SPEED = 0.010
ALIGNMENT_TOLERANCE = 0.006


def send(message):
    print(json.dumps(message, separators=(",", ":"), allow_nan=False), flush=True)


def dxf_entities(path):
    lines = path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
    pairs = [(code.strip(), value.strip()) for code, value in zip(lines[::2], lines[1::2])]
    reading_entities = False
    entity_type = None
    fields = {}
    for code, value in pairs:
        if (code, value) == ("2", "ENTITIES"):
            reading_entities = True
        if not reading_entities:
            continue
        if code == "0":
            if entity_type:
                yield entity_type, fields
            if value == "ENDSEC":
                break
            entity_type = value
            fields = {}
        else:
            fields[code] = value


def button_center(path, order):
    circles, labels = [], []
    for entity_type, fields in dxf_entities(path):
        if entity_type in ("TEXT", "MTEXT") and fields.get("1") == order:
            labels.append((float(fields["10"]), float(fields["20"])))
        if entity_type == "CIRCLE":
            circles.append((float(fields["10"]), float(fields["20"]), float(fields["40"])))
    if len(labels) != 1 or not circles:
        raise ValueError(f"Could not locate a unique label for {order} in {path}")
    label_x, label_y = labels[0]
    x, y, radius = min(circles, key=lambda c: math.hypot(c[0] - label_x, c[1] - label_y))
    if math.hypot(x - label_x, y - label_y) > radius:
        raise ValueError(f"No button circle at the label for {order}")
    return 0.44 + x / 1000, y / 1000


def find_button(order):
    path = Path("panel.dxf")
    if path.is_file():
        return button_center(path, order)
    candidates = []
    for path in sorted(Path("public").glob("*/panel.dxf")):
        initial = path.with_name("initial.json")
        if initial.is_file():
            if json.loads(initial.read_text()).get("order") != order:
                continue
        try:
            candidates.append(button_center(path, order))
        except ValueError:
            continue
    if candidates and all(center == candidates[0] for center in candidates):
        return candidates[0]
    raise FileNotFoundError(f"No unambiguous panel drawing for {order}")


def rotation_x_quarter(turn):
    c = int(turn == 0)
    return np.array(((1, 0, 0), (0, c, -turn), (0, turn, c)))


OFFSETS = np.array([origin[:3] for origin in JOINT_ORIGINS])
FIXED_ROTATIONS = [rotation_x_quarter(origin[3]) for origin in JOINT_ORIGINS]


def hand_pose(q):
    position = np.zeros(3)
    rotation = np.eye(3)
    origins, axes = [], []
    for offset, fixed, angle in zip(OFFSETS, FIXED_ROTATIONS, q):
        position = position + rotation @ offset
        rotation = rotation @ fixed
        origins.append(position)
        axes.append(rotation[:, 2])
        c, s = math.cos(angle), math.sin(angle)
        rotation = rotation @ np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))
    position = position + HAND_OFFSET * rotation[:, 2]
    axes = np.asarray(axes)
    jacobian = np.concatenate((np.cross(axes, position - origins), axes), axis=1).T
    return position, rotation, jacobian


class Panda:
    def __init__(self, state):
        self.q = np.asarray(state["q"][:7], dtype=float)
        bounds = np.asarray(state["bounds"][:7], dtype=float)
        self.lower = bounds[:, 0] + 0.008
        self.upper = bounds[:, 1] - 0.008
        position, rotation, _ = hand_pose(self.q)
        self.base_offset = np.asarray(state["hand"], dtype=float) - position
        angle = math.atan2(rotation[1, 0], rotation[0, 0])
        c, s = math.cos(angle), math.sin(angle)
        self.downward = np.array(((c, s, 0), (s, -c, 0), (0, 0, -1)))
        self.damping = np.eye(6) * 0.00015

    def target(self, hand_position):
        target = np.asarray(hand_position, dtype=float) - self.base_offset
        q = self.q
        for _ in range(32):
            position, rotation, jacobian = hand_pose(q)
            position_error = target - position
            rotation_error = 0.5 * np.cross(rotation.T, self.downward.T).sum(axis=0)
            if np.linalg.norm(position_error) < 0.00004 and np.linalg.norm(rotation_error) < 0.0004:
                self.q = q
                return [*q.tolist(), 0]
            error = np.concatenate((position_error, rotation_error))
            delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + self.damping, error)
            q = np.clip(q + np.clip(delta, -0.055, 0.055), self.lower, self.upper)
        raise RuntimeError(f"Cannot reach hand target {hand_position}")


def smoothstep(progress):
    p = max(0.0, min(1.0, progress))
    return p**3 * (10.0 + p * (-15.0 + 6.0 * p))


class WorkOrder:
    def __init__(self, state):
        self.order = state["order"]
        self.x, self.y = find_button(self.order)
        self.robot = Panda(state)
        self.start = np.asarray(state["hand"], dtype=float)
        self.transit = np.array([self.x, self.y, 0.420])
        self.hover = np.array([self.x, self.y, ABOVE_BUTTON])
        self.goal = self.start
        self.stage = "transit"
        self.stage_time = float(state["t"])
        self.retract_from = None
        self.released_at = None
        self.park = None
        self.seen_touch = []
        self.error = None
        print(f"Button {self.order} at ({self.x:.3f}, {self.y:.3f}) m", file=sys.stderr)

    def change_stage(self, stage, state):
        self.stage = stage
        self.stage_time = float(state["t"])
        print(
            f"{self.stage_time:.2f}s {stage} hand={state['hand']} touch={state['touch']}",
            file=sys.stderr,
        )

    def retract(self, state, error=None):
        # Keep the same horizontal setpoint until the fingers are above the cap.
        self.error = error
        self.retract_from = self.goal.copy()
        self.retract_from[2] = max(self.goal[2], float(state["hand"][2]))
        self.released_at = self.retract_from.copy()
        self.released_at[2] = max(self.retract_from[2], RELEASE_HEIGHT)
        self.park = self.released_at.copy()
        self.park[2] = max(self.released_at[2], LIFT_HEIGHT)
        self.change_stage("release", state)
        return self.retract_from

    def report(self, state):
        result = {
            "order": self.order,
            "touch": self.seen_touch,
            "hand": state["hand"],
        }
        if self.error:
            result["error"] = self.error
        return {"done": result}

    def step(self, state):
        elapsed = float(state["t"]) - self.stage_time
        hand = np.asarray(state["hand"], dtype=float)
        touch = state["touch"] or []
        for channel in touch:
            if channel not in self.seen_touch:
                self.seen_touch.append(channel)
        xy_error = np.linalg.norm(hand[:2] - self.hover[:2])

        if touch and self.stage in ("transit", "approach", "descend"):
            error = None if self.stage == "descend" else "Unexpected contact during approach"
            goal = self.retract(state, error)
        elif self.stage == "transit":
            goal = self.start + smoothstep(elapsed / 3.2) * (self.transit - self.start)
            if elapsed >= 3.2 and np.linalg.norm(hand - self.transit) < 0.009:
                self.change_stage("approach", state)
            elif elapsed > 4.4:
                goal = self.retract(state, "Could not settle at transit height")
        elif self.stage == "approach":
            goal = self.transit + smoothstep(elapsed / 2.4) * (self.hover - self.transit)
            if elapsed >= 2.4 and xy_error < ALIGNMENT_TOLERANCE and abs(hand[2] - ABOVE_BUTTON) < 0.009:
                self.change_stage("descend", state)
            elif elapsed > 3.6:
                goal = self.retract(state, "Could not align the hand above the button")
        elif self.stage == "descend":
            z = max(LOWEST_HAND, ABOVE_BUTTON - elapsed * DESCENT_SPEED)
            goal = np.array([self.x, self.y, z])
            if xy_error > ALIGNMENT_TOLERANCE or hand[2] < MIN_MEASURED_HAND:
                goal = self.retract(state, "Hand left the allowed pressing corridor")
            elif elapsed > (ABOVE_BUTTON - LOWEST_HAND) / DESCENT_SPEED + 0.25:
                goal = self.retract(state, "The button did not trigger within the allowed travel")
        elif self.stage == "release":
            goal = self.retract_from + smoothstep(elapsed / 0.68) * (self.released_at - self.retract_from)
            if elapsed >= 0.68 and hand[2] > 0.243:
                self.change_stage("lift", state)
            elif elapsed > 1.6:
                self.error = self.error or "Could not confirm release height"
                self.change_stage("lift", state)
        else:
            goal = self.released_at + smoothstep(elapsed / 1.35) * (self.park - self.released_at)
            if elapsed >= 1.55 and hand[2] > 0.265:
                return self.report(state)
            if elapsed > 3.0:
                self.error = self.error or "Could not confirm final lift height"
                return self.report(state)

        self.goal = goal
        return {"control": self.robot.target(goal)}


def main():
    work = None
    for line in sys.stdin:
        state = json.loads(line)
        try:
            if work is None:
                work = WorkOrder(state)
            command = work.step(state)
        except (ValueError, OSError, RuntimeError, np.linalg.LinAlgError) as exc:
            print(str(exc), file=sys.stderr)
            send({"done": {"order": state.get("order"), "error": str(exc)}})
            return
        send(command)
        if "done" in command:
            return


if __name__ == "__main__":
    main()
