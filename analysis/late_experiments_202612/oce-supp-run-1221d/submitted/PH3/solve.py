import json
import math
import sys
from pathlib import Path

import numpy as np


PANEL_ORIGIN = np.array([0.44, 0.0])
FREE_BUTTON_Z = 0.121
PANEL_Z = 0.090
# The distal end of the closed finger collision mesh is 112.258 mm from the hand.
FINGERTIP_REACH = 0.112258
HOVER_Z = FREE_BUTTON_Z + FINGERTIP_REACH + 0.012
PRESS_LIMIT_Z = PANEL_Z + FINGERTIP_REACH + 0.015
TRANSFER_Z = 0.34


def drawing_entities(path):
    """Read model-space entities from the group code/value pairs in an ASCII DXF."""
    with path.open(encoding="utf-8-sig", errors="replace") as drawing:
        pairs = iter(drawing)
        in_entities = False
        kind = None
        fields = {}
        for code_line, value_line in zip(pairs, pairs):
            code, value = int(code_line), value_line.strip()
            if not in_entities:
                in_entities = code == 2 and value == "ENTITIES"
                continue
            if code == 0:
                if kind is not None:
                    yield kind, fields
                if value == "ENDSEC":
                    return
                kind, fields = value, {}
            else:
                fields.setdefault(code, []).append(value)


def button_center(path, order):
    circles = []
    labels = []
    for kind, fields in drawing_entities(path):
        if fields.get(67, ["0"])[0] != "0" or kind not in {"CIRCLE", "TEXT", "MTEXT"}:
            continue
        xy = np.array([float(fields[10][0]), float(fields[20][0])])
        if kind == "CIRCLE":
            circles.append((xy, float(fields[40][0])))
        elif "".join(fields.get(3, []) + fields.get(1, [])).strip() == order:
            if kind == "TEXT" and (fields.get(72, ["0"])[0] != "0"
                                   or fields.get(73, ["0"])[0] != "0"):
                xy = np.array([float(fields[11][0]), float(fields[21][0])])
            labels.append(xy)

    if len(labels) != 1:
        raise ValueError(f"expected one drawing label for {order}, found {len(labels)}")

    candidates = []
    for xy, radius in circles:
        distance = np.linalg.norm(labels[0] - xy)
        if distance <= radius:
            candidates.append((distance, xy))
    if not candidates:
        raise ValueError(f"no button outline encloses the label {order}")
    return PANEL_ORIGIN + min(candidates, key=lambda candidate: candidate[0])[1] / 1000.0


# Joint frames and hand transform from the MuJoCo Menagerie Panda model:
# https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_emika_panda
JOINT_OFFSETS = np.array([[0, 0, 0.333], [0, 0, 0], [0, -0.316, 0],
                          [0.0825, 0, 0], [-0.0825, 0.384, 0], [0, 0, 0],
                          [0.088, 0, 0]])
JOINT_TWISTS = (0, -1, 1, 1, -1, 1, 1)
HAND_OFFSET = np.array([0, 0, 0.107])
HAND_YAW = -math.pi / 4.0
DOWN = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


def yaw(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


HAND_ROTATION = yaw(HAND_YAW)


def kinematics(q):
    position = np.zeros(3)
    rotation = np.eye(3)
    origins = np.empty((7, 3))
    axes = np.empty((7, 3))
    for i, (offset, twist, angle) in enumerate(zip(JOINT_OFFSETS, JOINT_TWISTS, q)):
        position += rotation @ offset
        if twist:
            rotation = np.column_stack((rotation[:, 0], twist * rotation[:, 2],
                                        -twist * rotation[:, 1]))
        origins[i] = position
        axes[i] = rotation[:, 2]
        rotation = rotation @ yaw(angle)
    position += rotation @ HAND_OFFSET
    jacobian = np.vstack((np.cross(axes, position - origins).T, axes.T))
    return position, rotation @ HAND_ROTATION, jacobian


def orientation_error(current, desired):
    return 0.5 * np.cross(current.T, desired.T).sum(axis=0)


def inverse_kinematics(target, seed, lower, upper):
    q = seed.copy()
    for _ in range(10):
        position, rotation, jacobian = kinematics(q)
        error = np.r_[target - position, orientation_error(rotation, DOWN)]
        if np.linalg.norm(error) < 2e-6:
            return q
        step = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 0.0001 * np.eye(6), error)
        q = np.clip(q + np.clip(step, -0.12, 0.12), lower, upper)
    if np.linalg.norm(error) > 0.003:
        raise ValueError(f"inverse kinematics failed at {target.tolist()}")
    return q


def log(message):
    print(message, file=sys.stderr, flush=True)


class ButtonPress:
    def __init__(self, state):
        self.order = str(state["order"]).strip()
        self.xy = button_center(Path("panel.dxf"), self.order)
        self.q_plan = np.array(state["q"][:7])
        self.lower, self.upper = np.array(state["bounds"][:7]).T
        self.fingers = float(state["bounds"][7][0])
        self.model_bias = np.array(state["hand"]) - kinematics(self.q_plan)[0]
        self.trim = np.zeros(7)
        self.touched = []
        self.activated_while_pressing = False
        self.retracted_at = None
        self.set_motion("transfer", state["t"], np.array(state["hand"]),
                        np.r_[self.xy, TRANSFER_Z], 3.5)
        log(f"Order {self.order}, button center {self.xy.tolist()}, model bias {self.model_bias.tolist()}")

    def set_motion(self, phase, time, start, goal, duration):
        self.phase = phase
        self.started = time
        self.start = start
        self.goal = goal
        self.duration = duration

    def retract(self, time, hand):
        self.set_motion("retract", time, hand, np.r_[hand[:2], max(TRANSFER_Z, hand[2])], 1.7)
        log(f"Retracting at {time:.2f}s, hand {hand.tolist()}, touch {self.touched}")

    def step(self, state):
        time = state["t"]
        hand = np.array(state["hand"])
        q = np.array(state["q"][:7])
        velocity = np.array(state["v"][:7])
        elapsed = time - self.started
        contacts = state.get("touch", [])
        for channel in contacts:
            if channel not in self.touched:
                self.touched.append(channel)
        if contacts and self.phase != "retract":
            self.activated_while_pressing = self.phase == "press"
            self.retract(time, hand)
        elif self.phase == "transfer" and elapsed >= self.duration + 0.35:
            self.set_motion("approach", time, self.goal, np.r_[self.xy, HOVER_Z], 1.8)
        elif self.phase == "approach" and elapsed >= self.duration + 0.4:
            if (np.linalg.norm(hand[:2] - self.xy) > 0.006
                    or abs(hand[2] - HOVER_Z) > 0.008 or max(state["q"][7:9]) > 0.004):
                self.retract(time, hand)
            else:
                self.set_motion("press", time, self.goal, np.r_[self.xy, PRESS_LIMIT_Z], 3.0)
                log(f"Aligned at {time:.2f}s, hand {hand.tolist()}")
        elif self.phase == "press":
            if (elapsed >= self.duration + 0.6 or np.linalg.norm(hand[:2] - self.xy) > 0.009
                    or hand[2] < PRESS_LIMIT_Z - 0.003):
                self.retract(time, hand)
        elif self.phase == "retract" and hand[2] > 0.27:
            if self.retracted_at is None:
                self.retracted_at = time
            if time - self.retracted_at >= 0.25 and (elapsed >= self.duration
                                                     or np.linalg.norm(velocity) < 0.025):
                log(f"Finished at {time:.2f}s, hand {hand.tolist()}, touch {contacts}")
                return {"done": {"order": self.order, "button": self.order,
                                 "touch": self.touched,
                                 "pressed": self.activated_while_pressing and len(self.touched) == 1,
                                 "released": bool(self.touched),
                                 "hand_z": float(hand[2])}}

        fraction = np.clip((time - self.started) / self.duration, 0.0, 1.0)
        smooth = fraction ** 3 * (10.0 + fraction * (-15.0 + 6.0 * fraction))
        target = self.start + smooth * (self.goal - self.start)
        self.q_plan = inverse_kinematics(target - self.model_bias, self.q_plan, self.lower, self.upper)

        # Correct the settled servo offset above the button, then keep it fixed during contact.
        if self.phase == "approach" and time - self.started > self.duration:
            self.trim = np.clip(self.trim + 0.08 * (self.q_plan - q), -0.018, 0.018)
        command = np.clip(self.q_plan + self.trim, self.lower, self.upper)
        return {"control": [*command.tolist(), self.fingers]}


def main():
    controller = None
    for line in sys.stdin:
        try:
            state = json.loads(line)
            if controller is None:
                controller = ButtonPress(state)
            command = controller.step(state)
        except (KeyError, OSError, ValueError, np.linalg.LinAlgError) as error:
            log(str(error))
            command = {"done": {"error": str(error)}}
        print(json.dumps(command, allow_nan=False, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
