#!/usr/bin/env python3
"""Press the panel button identified by the current work order."""

import json
import math
import sys
from pathlib import Path

import numpy as np


PANEL_X = 0.44
PANEL_TOP = 0.09
FREE_BUTTON_TOP = 0.121
NOMINAL_FINGER_REACH = 0.105
MAX_FINGER_REACH = 0.115
REQUIRED_TRAVEL = 0.006
APPROACH_HEIGHT = 0.245
TRANSFER_HEIGHT = 0.34
LIFT_HEIGHT = 0.32
PRESS_HEIGHT = FREE_BUTTON_TOP - REQUIRED_TRAVEL - 0.002 + NOMINAL_FINGER_REACH
MIN_HAND_HEIGHT = PANEL_TOP + MAX_FINGER_REACH + 0.009
TOOL_DOWN = np.array([0.0, 0.0, -1.0])
# Panda's fixed joint transforms. Each rotation listed here is about local X.
JOINT_TRANSFORMS = (
    ((0.0, 0.0, 0.333), 0),
    ((0.0, 0.0, 0.0), -1),
    ((0.0, -0.316, 0.0), 1),
    ((0.0825, 0.0, 0.0), 1),
    ((-0.0825, 0.384, 0.0), -1),
    ((0.0, 0.0, 0.0), 1),
    ((0.088, 0.0, 0.0), 1),
)
FLANGE_OFFSET = 0.107


def rotation_x(quarter_turns):
    sine = quarter_turns
    cosine = 1 - abs(quarter_turns)
    return np.array(((1, 0, 0), (0, cosine, -sine), (0, sine, cosine)))


FIXED_TRANSFORMS = tuple((np.asarray(offset), rotation_x(turns))
                         for offset, turns in JOINT_TRANSFORMS)


def button_from_drawing(path, order):
    lines = path.read_text(encoding="latin-1").splitlines()
    groups = [(int(code), value.strip()) for code, value in
              zip(lines[::2], lines[1::2])]
    start = groups.index((2, "ENTITIES")) + 1
    end = groups.index((0, "ENDSEC"), start)
    entities = []
    for code, value in groups[start:end]:
        if code == 0:
            entities.append((value, {}))
        else:
            entities[-1][1].setdefault(code, value)

    circles = []
    labels = []
    for kind, fields in entities:
        if kind == "CIRCLE":
            circles.append((float(fields[10]), float(fields[20]), float(fields[40])))
        elif kind in ("TEXT", "MTEXT") and fields.get(1) == order:
            labels.append((float(fields[10]), float(fields[20])))
    if len(labels) != 1:
        raise ValueError(f"Expected one label for button {order} in {path}")
    label_x, label_y = labels[0]
    matching_circles = [
        (x, y, radius) for x, y, radius in circles
        if math.hypot(x - label_x, y - label_y) <= radius
    ]
    if len(matching_circles) != 1:
        raise ValueError(f"Expected one circle containing the label for {order}")
    x, y, radius = matching_circles[0]
    return np.array([PANEL_X + x / 1000, y / 1000]), radius / 1000


def forward_kinematics(q):
    point = np.zeros(3)
    rotation = np.eye(3)
    origins = np.empty((7, 3))
    axes = np.empty((7, 3))
    for index, (angle, (offset, fixed_rotation)) in enumerate(zip(q, FIXED_TRANSFORMS)):
        point += rotation @ offset
        rotation = rotation @ fixed_rotation
        origins[index] = point
        axes[index] = rotation[:, 2]
        cosine, sine = math.cos(angle), math.sin(angle)
        x = rotation[:, 0].copy()
        y = rotation[:, 1].copy()
        rotation[:, 0] = cosine * x + sine * y
        rotation[:, 1] = -sine * x + cosine * y
    point += FLANGE_OFFSET * rotation[:, 2]
    jacobian = np.concatenate((np.cross(axes, point - origins), axes), axis=1).T
    return point, rotation, jacobian


def inverse_kinematics(q, goal, orientation, low, high):
    q = q.copy()
    for _ in range(12):
        point, rotation, jacobian = forward_kinematics(q)
        position_error = goal - point
        rotation_error = 0.5 * np.cross(rotation.T, orientation.T).sum(axis=0)
        if (np.linalg.norm(position_error) < 0.000025
                and np.linalg.norm(rotation_error) < 0.0002):
            return q
        residual = np.concatenate((position_error, rotation_error))
        step = jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + 0.000025 * np.eye(6), residual)
        q = np.clip(q + np.clip(step, -0.10, 0.10), low, high)
    point, rotation, _ = forward_kinematics(q)
    if (np.linalg.norm(point - goal) > 0.001
            or np.linalg.norm(rotation - orientation) > 0.02):
        raise ValueError(f"Cannot reach hand position {goal.tolist()}")
    return q


class Controller:
    def __init__(self, state):
        self.order = state["order"]
        self.center, self.radius = button_from_drawing(Path("panel.dxf"), self.order)
        self.channels = []
        self.touched_at = None
        self.failure = None
        self.position_integral = np.zeros(3)
        self.previous_time = state["t"]
        limits = np.asarray(state["bounds"], dtype=float)[:7]
        self.low, self.high = limits[:, 0] + 0.004, limits[:, 1] - 0.004
        self.target_q = np.asarray(state["q"][:7], dtype=float)
        hand = np.asarray(state["hand"], dtype=float)
        point, rotation, _ = forward_kinematics(self.target_q)
        self.model_offset = hand - point
        heading = rotation[:, 0].copy()
        heading[2] = 0
        heading /= np.linalg.norm(heading)
        self.orientation = np.column_stack((heading, np.cross(TOOL_DOWN, heading), TOOL_DOWN))
        self.move("transfer", state["t"], hand,
                  np.append(self.center, TRANSFER_HEIGHT), 3.5)
        print(f"{self.order} at {self.center.tolist()}", file=sys.stderr)

    def move(self, phase, time, start, end, duration):
        self.phase = phase
        self.phase_time = time
        self.start = np.asarray(start, dtype=float)
        self.end = np.asarray(end, dtype=float)
        self.duration = duration
        print(f"{phase} at {time:.2f} s, goal {self.end.tolist()}", file=sys.stderr)

    def report(self, state):
        report = {
            "order": self.order,
            "button_center_m": self.center.tolist(),
            "touch": self.channels,
            "final_hand_m": state["hand"],
            "success": self.touched_at is not None and self.failure is None,
        }
        if self.touched_at is not None:
            report["touch_time_s"] = self.touched_at
        if self.failure is not None:
            report["error"] = self.failure
        return {"done": report}

    def command(self, state):
        time = state["t"]
        hand = np.asarray(state["hand"], dtype=float)
        for channel in state["touch"]:
            if channel not in self.channels:
                self.channels.append(channel)
        if self.phase != "lift" and time > 25:
            self.failure = "Motion timed out"
            self.lift(time, hand)
        if self.channels and self.touched_at is None:
            self.touched_at = time
            print(f"Touch at {time:.2f} s, hand {hand.tolist()}, "
                  f"channels {self.channels}", file=sys.stderr)
            if self.phase != "press" or len(self.channels) != 1:
                self.failure = "Unexpected contact"
            self.lift(time, hand)
        if len(self.channels) > 1:
            self.failure = "Multiple channels triggered"

        elapsed = time - self.phase_time
        arrived = elapsed >= self.duration and np.linalg.norm(hand - self.end) < 0.003
        if self.phase == "transfer" and arrived:
            self.move("approach", time, self.end,
                      np.append(self.center, APPROACH_HEIGHT), 1.8)
        elif self.phase == "approach" and arrived:
            self.move("press", time, self.end,
                      np.append(self.center, PRESS_HEIGHT), 4.4)
        elif self.phase == "press":
            if np.linalg.norm(hand[:2] - self.center) > min(0.007, self.radius / 3):
                self.failure = "Hand left the button center during approach"
                self.lift(time, hand)
            elif hand[2] < MIN_HAND_HEIGHT:
                self.failure = "Reached the minimum clearance above the panel"
                self.lift(time, hand)
            elif elapsed > self.duration + 0.45:
                self.failure = "The button did not trigger"
                self.lift(time, hand)
        elif self.phase == "lift" and hand[2] > 0.24 and (
                arrived or elapsed > self.duration + 2.0):
            print(f"Lift complete at {time:.2f} s, hand {hand.tolist()}", file=sys.stderr)
            return self.report(state)

        fraction = float(np.clip((time - self.phase_time) / self.duration, 0, 1))
        blend = fraction ** 3 * (10 + fraction * (-15 + 6 * fraction))
        goal = self.start + blend * (self.end - self.start)
        dt = time - self.previous_time
        self.previous_time = time
        tracking_error = goal - hand
        self.position_integral = np.clip(
            self.position_integral + 2.0 * dt * tracking_error, -0.014, 0.014)
        corrected_goal = goal + 0.25 * tracking_error + self.position_integral
        corrected_goal[2] = max(MIN_HAND_HEIGHT, corrected_goal[2])
        self.target_q = inverse_kinematics(
            self.target_q, corrected_goal - self.model_offset,
            self.orientation, self.low, self.high)
        return {"control": [*self.target_q.tolist(), 0]}

    def lift(self, time, hand):
        end = hand.copy()
        end[2] = max(LIFT_HEIGHT, hand[2])
        self.move("lift", time, hand, end, 2.0)


def main():
    controller = None
    for line in sys.stdin:
        state = json.loads(line)
        try:
            if controller is None:
                controller = Controller(state)
            response = controller.command(state)
        except (OSError, ValueError, KeyError, np.linalg.LinAlgError) as error:
            print(error, file=sys.stderr)
            response = {"done": {"order": state.get("order"), "success": False,
                                 "error": str(error)}}
        print(json.dumps(response, allow_nan=False), flush=True)
        if "done" in response:
            break


if __name__ == "__main__":
    main()
