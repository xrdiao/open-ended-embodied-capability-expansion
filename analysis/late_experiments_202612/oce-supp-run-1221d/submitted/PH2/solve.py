"""Press the button identified by the order on the supplied panel drawing."""

import json
import math
from pathlib import Path
import sys

import numpy as np


# Panda joint frames and hand geometry from MuJoCo Menagerie.
# https://github.com/google-deepmind/mujoco_menagerie/blob/main/franka_emika_panda/panda.xml
JOINT_OFFSETS = np.array([
    [0, 0, 0.333], [0, 0, 0], [0, -0.316, 0], [0.0825, 0, 0],
    [-0.0825, 0.384, 0], [0, 0, 0], [0.088, 0, 0],
])
JOINT_ROLLS = (0, -1, 1, 1, -1, 1, 1)
HAND_OFFSET = 0.107
FINGERTIP_OFFSET = 0.0584 + 0.053
BUTTON_TOP = 0.121
HOVER_Z = BUTTON_TOP + FINGERTIP_OFFSET + 0.017
LOWEST_TARGET_Z = BUTTON_TOP + FINGERTIP_OFFSET - 0.016
LIFT_Z = 0.32
DOWNWARD = np.array([0.0, 0.0, -1.0])


def log(message):
    print(message, file=sys.stderr, flush=True)


def drawing_entities(path):
    # ASCII DXF stores a group code and value on alternating lines.
    lines = path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
    tags = list(zip(map(int, lines[::2]), (line.strip() for line in lines[1::2])))
    start = tags.index((2, "ENTITIES")) + 1
    kind = None
    fields = {}
    for code, value in tags[start:]:
        if code == 0:
            if kind:
                yield kind, fields
            if value == "ENDSEC":
                return
            kind, fields = value, {}
        else:
            fields.setdefault(code, value)


def button_center(path, order):
    circles = []
    labels = []
    for kind, fields in drawing_entities(path):
        if fields.get(67) == "1":
            continue
        if kind == "CIRCLE":
            center = np.array([float(fields[10]), float(fields[20])])
            circles.append((center, float(fields[40])))
        if kind in ("TEXT", "MTEXT") and fields.get(1, "").casefold() == order.casefold():
            aligned = fields.get(72, "0") != "0" or fields.get(73, "0") != "0"
            x, y = (11, 21) if kind == "TEXT" and aligned and 11 in fields else (10, 20)
            labels.append(np.array([float(fields[x]), float(fields[y])]))

    matches = [
        (center, radius)
        for center, radius in circles
        if any(np.linalg.norm(center - label) < radius for label in labels)
    ]
    if len(matches) != 1:
        raise ValueError(f"Expected one button circle for {order}, found {len(matches)}")
    center, radius = matches[0]
    if radius < 15.0:
        raise ValueError(f"Insufficient room for the closed fingers of the Panda on {order}")
    return center / 1000.0 + [0.44, 0.0]


def locate_drawing():
    directories = (Path.cwd(), Path("/input"), Path("/scene"), Path(__file__).parent)
    for directory in directories:
        path = directory / "panel.dxf"
        if path.is_file():
            return path
    raise FileNotFoundError(f"panel.dxf missing; cwd={Path.cwd()}, files={list(Path.cwd().iterdir())}")


def forward_kinematics(joints):
    point = np.zeros(3)
    rotation = np.eye(3)
    origins = np.empty((7, 3))
    axes = np.empty((7, 3))
    for i, (angle, offset, roll) in enumerate(zip(joints, JOINT_OFFSETS, JOINT_ROLLS)):
        point += rotation @ offset
        # The fixed roll at each joint is zero or exactly a quarter turn.
        if roll:
            rotation = np.column_stack((rotation[:, 0], rotation[:, 2] * roll,
                                        rotation[:, 1] * -roll))
        origins[i] = point
        axes[i] = rotation[:, 2]
        c, s = math.cos(angle), math.sin(angle)
        rotation = np.column_stack((c * rotation[:, 0] + s * rotation[:, 1],
                                    -s * rotation[:, 0] + c * rotation[:, 1],
                                    rotation[:, 2]))
    point += HAND_OFFSET * rotation[:, 2]
    c = math.sqrt(0.5)
    rotation = np.column_stack((c * (rotation[:, 0] - rotation[:, 1]),
                                c * (rotation[:, 0] + rotation[:, 1]), rotation[:, 2]))
    return point, rotation, origins, axes


def inverse_kinematics(goal, orientation, seed, limits):
    joints = seed.copy()
    scale = 0.30
    damping = np.eye(6) * 0.012**2
    for _ in range(35):
        point, rotation, origins, axes = forward_kinematics(joints)
        rotation_error = 0.5 * np.cross(rotation.T, orientation.T).sum(axis=0)
        position_error = goal - point
        if np.linalg.norm(position_error) < 2e-6 and np.linalg.norm(rotation_error) < 2e-5:
            return joints
        error = np.r_[position_error, scale * rotation_error]
        jacobian = np.vstack((np.cross(axes, point - origins).T, scale * axes.T))
        delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping, error)
        joints = np.clip(joints + np.clip(delta, -0.12, 0.12), limits[:, 0], limits[:, 1])
    raise ValueError(f"IK could not reach {goal.round(4).tolist()}")


class ButtonPress:
    def __init__(self, first):
        self.order = str(first["order"]).strip()
        self.center = button_center(locate_drawing(), self.order)
        self.limits = np.asarray(first["bounds"], dtype=float)[:7]
        self.reference = np.asarray(first["q"][:7])
        _, rotation, _, _ = forward_kinematics(self.reference)
        horizontal = np.r_[rotation[:2, 0], 0.0]
        horizontal /= np.linalg.norm(horizontal)
        self.orientation = np.column_stack((horizontal, np.cross(DOWNWARD, horizontal), DOWNWARD))
        self.triggered = []
        self.next_log = 0.0
        log(f"Order {self.order}, button center {self.center.round(4).tolist()} m")
        first_goal = np.r_[self.center, LIFT_Z]
        duration = max(2.0, np.linalg.norm(first_goal - first["hand"]) / 0.095)
        self.move("travel", first, first_goal, duration)

    def move(self, phase, state, goal, duration):
        self.phase = phase
        self.start_time = state["t"]
        self.start_point = np.asarray(state["hand"], dtype=float)
        self.goal = np.asarray(goal, dtype=float)
        self.duration = duration
        self.reference = np.asarray(state["q"][:7])
        log(f"{state['t']:.2f} {phase} {self.start_point.round(4).tolist()} -> "
            f"{self.goal.round(4).tolist()} touch={state['touch']}")

    def step(self, state):
        t = state["t"]
        hand = np.asarray(state["hand"])
        joints = np.asarray(state["q"][:7])
        fingers = state["q"][7:9]
        touches = state["touch"]
        elapsed = t - self.start_time
        if touches and self.phase != "lift":
            self.triggered = touches
            # Begin with the measured pose so the command immediately unloads the button.
            self.move("lift", state, np.r_[hand[:2], LIFT_Z], 1.65)
        elif self.phase == "travel" and elapsed >= self.duration + 0.35:
            if max(fingers) > 0.003 or np.linalg.norm(hand[:2] - self.center) > 0.008:
                if elapsed > self.duration + 2.0:
                    return self.report(state, "approach did not settle")
            else:
                self.move("approach", state, np.r_[self.center, HOVER_Z], 1.55)
        elif self.phase == "approach" and elapsed >= self.duration + 0.45:
            if np.linalg.norm(hand[:2] - self.center) < 0.005 and abs(hand[2] - HOVER_Z) < 0.006:
                self.move("press", state, np.r_[self.center, LOWEST_TARGET_Z], 4.8)
            elif elapsed >= self.duration + 1.8:
                self.move("lift", state, np.r_[hand[:2], LIFT_Z], 1.65)
        elif self.phase == "press":
            if elapsed >= self.duration + 0.6 or np.linalg.norm(hand[:2] - self.center) > 0.006:
                self.move("lift", state, np.r_[hand[:2], LIFT_Z], 1.65)
            elif t >= self.next_log:
                log(f"{t:.2f} pressing hand={hand.round(5).tolist()} touch={touches}")
                self.next_log = t + 0.5
        elif self.phase == "lift" and elapsed >= self.duration + 0.35:
            if hand[2] > 0.25:
                return self.report(state, "completed" if self.triggered else "no trigger detected")

        progress = min(1.0, (t - self.start_time) / self.duration)
        fraction = progress**3 * (10.0 + progress * (-15.0 + 6.0 * progress))
        point = self.start_point + fraction * (self.goal - self.start_point)
        self.reference = inverse_kinematics(point, self.orientation, self.reference, self.limits)
        # Modest position feedback reduces tracking error without a large step on contact.
        correction = np.clip(0.7 * (self.reference - joints), -0.012, 0.012)
        command = np.clip(self.reference + correction, self.limits[:, 0], self.limits[:, 1])
        return {"control": [*command.tolist(), 0.0]}

    def report(self, state, status):
        height = state["hand"][2]
        log(f"{state['t']:.2f} {status}, hand_z={height:.4f}, "
            f"triggered={self.triggered}, touch={state['touch']}")
        return {"done": {"order": self.order, "touch": self.triggered,
                         "released": bool(self.triggered) and height > 0.24,
                         "hand_z": height, "status": status}}


def main():
    controller = None
    for line in sys.stdin:
        state = json.loads(line)
        try:
            if controller is None:
                controller = ButtonPress(state)
            command = controller.step(state)
        except (OSError, ValueError, KeyError, np.linalg.LinAlgError) as error:
            log(f"Stopped at t={state.get('t')}: {error}")
            command = {"done": {"order": state.get("order"), "status": str(error)}}
        print(json.dumps(command, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
