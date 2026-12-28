#!/usr/bin/env python3
"""Read the panel drawing and operate the requested Panda pushbutton."""

import json
import math
from pathlib import Path
import sys

import numpy as np


# Joint origins from the MoveIt Panda URDF, in metres and radians.
JOINT_ORIGINS = np.array([
    [0, 0, 0.333],
    [0, 0, 0],
    [0, -0.316, 0],
    [0.0825, 0, 0],
    [-0.0825, 0.384, 0],
    [0, 0, 0],
    [0.088, 0, 0],
])
JOINT_ROLLS = (0, -math.pi / 2, math.pi / 2, math.pi / 2,
               -math.pi / 2, math.pi / 2, math.pi / 2)
HAND_OFFSET = 0.107
PANEL_ORIGIN = np.array([0.44, 0.0])
BUTTON_TOP = 0.121
# Public scenes actuate with the hand reference at about 0.226 m.
APPROACH_HEIGHT = BUTTON_TOP + 0.121
PRESS_HEIGHT = BUTTON_TOP + 0.099
MIN_PRESS_HEIGHT = BUTTON_TOP + 0.095
RELEASE_HEIGHT = BUTTON_TOP + 0.131
LIFT_HEIGHT = 0.32


def log(*args):
    print(*args, file=sys.stderr, flush=True)


def report(order, touches, status, hand_height):
    return {"done": {"button": order, "touch": touches,
                     "status": status, "hand_z": float(hand_height)}}


def drawing_path():
    for directory in (Path.cwd(), Path("/input"), Path("/inputs"),
                      Path("/scene"), Path(__file__).resolve().parent):
        candidate = directory / "panel.dxf"
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f"panel.dxf (working directory: {Path.cwd()})")


def button_center(path, order):
    lines = path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
    pairs = [(int(code), value.strip()) for code, value in zip(lines[::2], lines[1::2])]
    start = pairs.index((2, "ENTITIES")) + 1
    end = pairs.index((0, "ENDSEC"), start)
    circles = []
    labels = []
    entity, fields = "", {}
    for code, value in pairs[start:end + 1]:
        if code != 0:
            fields.setdefault(code, value)
            continue
        if entity == "CIRCLE":
            circles.append((np.array([float(fields[10]), float(fields[20])]),
                            float(fields[40])))
        elif entity in ("TEXT", "MTEXT") and fields.get(1, "").casefold() == order.casefold():
            use_alignment = entity == "TEXT" and (
                int(fields.get(72, 0)) != 0 or int(fields.get(73, 0)) != 0
            )
            anchors = (11, 21) if use_alignment and 11 in fields else (10, 20)
            labels.append(np.array([float(fields[anchors[0]]), float(fields[anchors[1]])]))
        entity, fields = value, {}
    if len(labels) != 1 or not circles:
        raise ValueError(f"expected one drawing label for {order}")
    nearest = sorted(circles, key=lambda circle: np.linalg.norm(circle[0] - labels[0]))
    center, radius = nearest[0]
    distance = np.linalg.norm(center - labels[0])
    if distance > radius or (
        len(nearest) > 1 and np.linalg.norm(nearest[1][0] - labels[0]) - distance < 1.0
    ):
        raise ValueError(f"ambiguous button circle for {order}")
    return PANEL_ORIGIN + center / 1000.0


def rot_x(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


JOINT_FRAMES = [rot_x(roll) for roll in JOINT_ROLLS]


def kinematics(q, jacobian=False):
    position, rotation = np.zeros(3), np.eye(3)
    origins, axes = [], []
    for offset, frame, angle in zip(JOINT_ORIGINS, JOINT_FRAMES, q):
        position = position + rotation @ offset
        rotation = rotation @ frame
        if jacobian:
            origins.append(position)
            axes.append(rotation[:, 2])
        rotation = rotation @ rot_z(angle)
    position = position + HAND_OFFSET * rotation[:, 2]
    if not jacobian:
        return position, rotation
    linear = np.cross(axes, position - np.array(origins))
    return position, rotation, np.hstack((linear, axes)).T


def inverse_pose(position, rotation, seed, limits):
    q = seed.copy()
    for _ in range(12):
        actual, orientation, jacobian = kinematics(q, jacobian=True)
        angular_error = 0.5 * np.cross(orientation.T, rotation.T).sum(axis=0)
        error = np.r_[position - actual, angular_error]
        if np.linalg.norm(error) < 1e-6:
            break
        step = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 2e-5 * np.eye(6), error)
        q = np.clip(q + step / max(1.0, np.max(np.abs(step)) / 0.10),
                    limits[:, 0], limits[:, 1])
    return q


class ButtonMotion:
    def __init__(self, state, center):
        self.order = state["order"]
        self.center = center
        self.limits = np.array(state["bounds"][:7], dtype=float)
        self.q_ref = np.array(state["q"][:7], dtype=float)
        self.integral = np.zeros(7)
        self.start_hand = np.array(state["hand"], dtype=float)
        self.model_offset = self.start_hand - kinematics(self.q_ref)[0]
        # Point the fingers vertically down while preserving the initial wrist heading.
        self.rotation = rot_x(math.pi) @ rot_z(-math.pi / 4)
        self.touch = []
        self.original_touch = list(state.get("touch", []))
        self.status = "unconfirmed"
        self.last_time = state["t"] - 0.02
        self.travel("align", self.start_hand, self.above(0.36), state["t"], 3.5)

    def above(self, height):
        return np.r_[self.center, height]

    def travel(self, phase, start, goal, now, duration):
        self.phase = phase
        self.phase_start = now
        self.start = start
        self.goal = goal
        self.duration = duration
        log(phase, f"t={now:.2f}", f"hand={start.round(5).tolist()}",
            f"goal={goal.round(5).tolist()}")

    def withdraw(self, hand, now):
        goal = hand.copy()
        if hand[2] < RELEASE_HEIGHT:
            goal[2] = RELEASE_HEIGHT
            self.travel("release", hand, goal, now, 0.9)
        else:
            goal[2] = max(LIFT_HEIGHT, hand[2])
            self.travel("lift", hand, goal, now, 1.6)

    def step(self, state):
        now = state["t"]
        elapsed = min(max(now - self.last_time, 0.0), 0.05)
        self.last_time = now
        hand = np.array(state["hand"], dtype=float)
        q = np.array(state["q"][:7], dtype=float)
        current_touch = list(state.get("touch", []))
        new_touch = [channel for channel in current_touch if channel not in self.original_touch]
        if new_touch:
            for channel in new_touch:
                if channel not in self.touch:
                    self.touch.append(channel)
                    log("touch", channel, f"t={now:.2f}", hand.round(5).tolist())
            if self.phase not in ("release", "lift"):
                self.status = "pressed" if self.phase == "press" else "unexpected_contact"
                self.withdraw(hand, now)
            if len(self.touch) > 1:
                self.status = "unexpected_contact"

        age = now - self.phase_start
        if self.phase in ("align", "approach") and age >= self.duration:
            if np.linalg.norm(hand - self.goal) < 0.003:
                if self.phase == "align":
                    self.travel("approach", self.goal, self.above(APPROACH_HEIGHT), now, 2.3)
                else:
                    self.travel("press", self.goal, self.above(PRESS_HEIGHT), now, 4.0)
            elif age >= self.duration + 3.0:
                self.status = "alignment_failed"
                self.withdraw(hand, now)
        elif self.phase == "press":
            if np.linalg.norm(hand[:2] - self.center) > 0.007 or hand[2] < MIN_PRESS_HEIGHT:
                self.status = "press_aborted"
                self.withdraw(hand, now)
            elif age >= self.duration + 0.35:
                self.withdraw(hand, now)
        elif self.phase == "release" and age >= self.duration:
            if hand[2] >= RELEASE_HEIGHT - 0.006 or age >= self.duration + 2.0:
                goal = self.goal.copy()
                goal[2] = LIFT_HEIGHT
                self.travel("lift", self.goal, goal, now, 1.6)
        elif self.phase == "lift" and age >= self.duration:
            if hand[2] >= LIFT_HEIGHT - 0.01:
                log("finish", self.status, f"t={now:.2f}", hand.round(5).tolist())
                status = "pressed_and_released" if self.status == "pressed" else self.status
                return report(self.order, self.touch, status, hand[2])
            if age >= self.duration + 3.0:
                return report(self.order, self.touch, "lift_failed", hand[2])

        progress = float(np.clip((now - self.phase_start) / self.duration, 0.0, 1.0))
        blend = progress**3 * (10 + progress * (-15 + 6 * progress))
        position = self.start + blend * (self.goal - self.start)
        self.q_ref = inverse_pose(position - self.model_offset, self.rotation,
                                  self.q_ref, self.limits)
        # Remove static servo sag, with limited correction during button contact.
        bound = 0.012 if self.phase == "press" else 0.05
        self.integral = np.clip(self.integral + 1.6 * elapsed * (self.q_ref - q), -bound, bound)
        target = np.clip(self.q_ref + self.integral, self.limits[:, 0], self.limits[:, 1])
        return {"control": [*target.tolist(), 0.0]}


def main():
    motion = None
    for line in sys.stdin:
        state = json.loads(line)
        if motion is None:
            order = state["order"]
            try:
                drawing = drawing_path()
                center = button_center(drawing, order)
                log("button", order, center.tolist(), drawing)
                motion = ButtonMotion(state, center)
            except (OSError, ValueError, KeyError) as error:
                log(error)
                print(json.dumps(report(order, [], "drawing_error", state["hand"][2])), flush=True)
                return
        command = motion.step(state)
        print(json.dumps(command, allow_nan=False, separators=(",", ":")), flush=True)
        if "done" in command:
            return


if __name__ == "__main__":
    main()
