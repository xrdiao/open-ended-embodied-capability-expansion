import json
import math
from pathlib import Path
import sys

import numpy as np


# Joint origins and fixed roll rotations of the Panda's arm.
JOINTS = (
    ((0, 0, 0.333), 0),
    ((0, 0, 0), -1),
    ((0, -0.316, 0), 1),
    ((0.0825, 0, 0), 1),
    ((-0.0825, 0.384, 0), -1),
    ((0, 0, 0), 1),
    ((0.088, 0, 0), 1),
)

# The parallel fingers face the panel with their closing axis along world x.
DOWN = np.array(((0, 1, 0), (1, 0, 0), (0, 0, -1)), dtype=float)
CLEARANCE = 0.33
PREPRESS = 0.244
# The public runs register a press near a hand height of 0.226 m.
# These limits allow a few millimeters of margin while keeping clear of the panel.
LOWEST_GOAL = 0.221
LOWEST_HAND = 0.220
PRESS_STEP = 0.00008


def log(message):
    print(message, file=sys.stderr, flush=True)


def emit(command):
    print(json.dumps(command, separators=(",", ":")), flush=True)


def drawing_path():
    for folder in (Path.cwd(), Path(__file__).resolve().parent, Path("/scene")):
        direct = folder / "panel.dxf"
        if direct.is_file():
            return direct
        for subdirectory in ("input", "inputs", "assets"):
            candidate = folder / subdirectory / "panel.dxf"
            if candidate.is_file():
                return candidate
    raise FileNotFoundError(f"panel.dxf unavailable in {Path.cwd()}")


def drawing_entities(path):
    with path.open(encoding="latin-1") as stream:
        pairs = ((int(code.strip()), value.strip()) for code, value in zip(stream, stream))
        for pair in pairs:
            if pair == (2, "ENTITIES"):
                break
        kind, fields = "", {}
        for code, value in pairs:
            if code == 0:
                if kind:
                    yield kind, fields
                if value == "ENDSEC":
                    return
                kind, fields = value, {}
            else:
                fields[code] = value


def locate_button(path, order):
    circles, labels = [], []
    for kind, fields in drawing_entities(path):
        if kind == "CIRCLE":
            circles.append((float(fields[10]), float(fields[20]), float(fields[40])))
        if kind == "TEXT" and fields.get(1) == str(order):
            labels.append((float(fields[10]), float(fields[20])))
    if len(labels) != 1 or not circles:
        raise ValueError(f"Cannot uniquely locate label {order}")
    x_label, y_label = labels[0]
    distances = sorted(
        (math.hypot(x - x_label, y - y_label), x, y, radius)
        for x, y, radius in circles
    )
    distance, x, y, radius = distances[0]
    if distance > radius or (len(distances) > 1 and distances[1][0] < distance + 1):
        raise ValueError(f"No unambiguous button outline for label {order}")
    return np.array((0.44 + x / 1000, y / 1000))


def kinematics(q):
    origin = np.zeros(3)
    rotation = np.eye(3)
    origins = np.empty((3, 7))
    axes = np.empty((3, 7))
    for index, ((offset, roll), angle) in enumerate(zip(JOINTS, q)):
        origin += rotation @ offset
        if roll:
            rotation = np.column_stack(
                (rotation[:, 0], roll * rotation[:, 2], -roll * rotation[:, 1])
            )
        origins[:, index] = origin
        axes[:, index] = rotation[:, 2]
        c, s = math.cos(angle), math.sin(angle)
        rotation = rotation @ ((c, -s, 0), (s, c, 0), (0, 0, 1))

    hand = origin + 0.107 * rotation[:, 2]
    c = math.sqrt(0.5)
    rotation = rotation @ ((c, c, 0), (-c, c, 0), (0, 0, 1))
    jacobian = np.concatenate((np.cross(axes.T, (hand[:, None] - origins).T).T, axes))
    return hand, rotation, jacobian


def inverse_kinematics(target, seed, limits):
    q = seed.copy()
    damping = np.diag((1e-5,) * 3 + (4e-5,) * 3)
    for _ in range(30):
        hand, rotation, jacobian = kinematics(q)
        translation = target - hand
        turning = 0.5 * np.cross(rotation.T, DOWN.T).sum(axis=0)
        if np.linalg.norm(translation) < 0.000025 and np.linalg.norm(turning) < 0.00015:
            return q
        increment = jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + damping, np.concatenate((translation, turning))
        )
        increment /= max(1, np.max(np.abs(increment)) / 0.12)
        q = np.clip(q + increment, limits[:, 0], limits[:, 1])
    raise ValueError(f"IK failed at {target.tolist()} with seed {seed.tolist()}")


def trajectory(start, end, elapsed, duration):
    u = min(1.0, max(0.0, elapsed / duration))
    blend = u ** 3 * (10 + u * (-15 + 6 * u))
    return start + blend * (end - start)


class Controller:
    def __init__(self, initial):
        self.order = initial["order"]
        self.xy = locate_button(drawing_path(), self.order)
        self.seed = np.asarray(initial["q"][:7])
        self.limits = np.asarray(initial["bounds"][:7])
        self.start = np.asarray(initial["hand"])
        model, _, _ = kinematics(self.seed)
        if np.linalg.norm(model - self.start) > 0.003:
            raise ValueError(f"Hand calibration differs by {model - self.start}")
        self.above = np.r_[self.xy, CLEARANCE]
        self.prepress = np.r_[self.xy, PREPRESS]
        self.phase = "transfer"
        self.phase_start = initial["t"]
        self.press_z = PREPRESS
        self.actuator_bias = np.zeros(7)
        self.touched = []
        self.contact_hand = None
        self.lowest_hand = float(self.start[2])
        self.lift_start = self.start
        self.lift_end = self.above
        self.press_exhausted_at = None
        log(f"Order {self.order}, button center {self.xy.tolist()} m")

    def advance(self, phase, now):
        self.phase = phase
        self.phase_start = now
        log(f"{now:.2f} {phase}")

    def lift(self, now, hand, touches):
        self.touched = list(touches)
        if touches:
            self.contact_hand = hand.tolist()
        self.lift_start = hand
        self.lift_end = np.r_[hand[:2], max(CLEARANCE, hand[2])]
        log(f"{now:.2f} touch={touches} hand={hand.tolist()}")
        self.advance("lift", now)

    def step(self, state):
        now = state["t"]
        hand = np.asarray(state["hand"])
        touches = state["touch"]
        self.lowest_hand = min(self.lowest_hand, hand[2])
        if touches and self.phase != "lift":
            self.lift(now, hand, touches)

        elapsed = now - self.phase_start
        if self.phase == "transfer":
            target = trajectory(self.start, self.above, elapsed, 3.0)
            if elapsed >= 3.0 and np.linalg.norm(hand - self.above) < 0.002:
                self.advance("approach", now)
            elif elapsed > 8.0:
                self.lift(now, hand, touches)

        elif self.phase == "approach":
            target = trajectory(self.above, self.prepress, elapsed, 2.0)
            centered = np.linalg.norm(hand - self.prepress) < 0.0015
            fingers_closed = max(map(abs, state["q"][7:9])) < 0.002
            if elapsed >= 2.0 and centered and fingers_closed:
                self.advance("press", now)
            elif elapsed > 6.0:
                self.lift(now, hand, touches)

        elif self.phase == "press":
            if hand[2] <= LOWEST_HAND or np.linalg.norm(hand[:2] - self.xy) > 0.004:
                self.lift(now, hand, touches)
                target = self.lift_start
            else:
                self.press_z = max(LOWEST_GOAL, self.press_z - PRESS_STEP)
                target = np.r_[self.xy, self.press_z]
                if self.press_z <= LOWEST_GOAL:
                    if self.press_exhausted_at is None:
                        self.press_exhausted_at = now
                    elif now - self.press_exhausted_at >= 0.6:
                        self.lift(now, hand, touches)
                        target = self.lift_start

        else:
            target = trajectory(self.lift_start, self.lift_end, elapsed, 2.0)
            if elapsed >= 2.4 and hand[2] > 0.24:
                log(f"Final hand={hand.tolist()} touch={touches} min_z={self.lowest_hand:.5f}")
                return {"done": {
                    "order": self.order,
                    "button_center_m": self.xy.tolist(),
                    "touch": self.touched,
                    "contact_hand_m": self.contact_hand,
                    "final_hand_m": hand.tolist(),
                    "final_touch": touches,
                    # Touch records triggered channels and persists after physical release.
                    "released": self.contact_hand is not None,
                    "lifted": True,
                }}
            if elapsed > 10:
                raise ValueError(f"Lift did not reach clearance: {hand.tolist()}")

        self.seed = inverse_kinematics(target, self.seed, self.limits)
        # Correct actuator tracking error in free space and freeze the correction during contact.
        if self.phase in ("transfer", "approach", "lift") and hand[2] > 0.23:
            tracking_error = self.seed - np.asarray(state["q"][:7])
            self.actuator_bias = np.clip(self.actuator_bias + 0.04 * tracking_error, -0.025, 0.025)
        joint_goals = np.clip(
            self.seed + self.actuator_bias, self.limits[:, 0], self.limits[:, 1]
        )
        return {"control": joint_goals.tolist() + [0]}


def main():
    first = sys.stdin.readline()
    if not first:
        return
    initial = json.loads(first)
    try:
        controller = Controller(initial)
        state = initial
        while True:
            command = controller.step(state)
            emit(command)
            if "done" in command:
                return
            line = sys.stdin.readline()
            if not line:
                return
            state = json.loads(line)
    except (OSError, ValueError, KeyError, np.linalg.LinAlgError) as error:
        log(str(error))
        emit({"done": {"order": initial.get("order"), "error": str(error)}})


if __name__ == "__main__":
    main()
