"""Panda panel button controller for the line-oriented device interface."""

import json
import math
from pathlib import Path
import sys

import numpy as np
from shapely.geometry import Point, Polygon


DT = 0.02
ORIGIN = np.array([0.44, 0.0])
PANEL_TOP = 0.090
BUTTON_TOP = 0.121
HAND_TO_PAD = 0.0584 + 0.0530
APPROACH_Z = 0.345
READY_Z = BUTTON_TOP + HAND_TO_PAD + 0.007
PRESS_Z = BUTTON_TOP + HAND_TO_PAD - 0.014
LIFT_Z = 0.325
RELEASE_Z = 0.250
FOOTPRINT = 0.016
HORIZONTAL_LIMIT = 0.004

# Fixed frame translations and rolls from MuJoCo Menagerie's Panda model.
LINK_OFFSETS = np.array([
    [0, 0, .333],
    [0, 0, 0],
    [0, -.316, 0],
    [.0825, 0, 0],
    [-.0825, .384, 0],
    [0, 0, 0],
    [.088, 0, 0],
])
ROLLS = (0, -1, 1, 1, -1, 1, 1)
IDENTITY_6 = np.eye(6)


def z_rotation(cosine, sine):
    return np.array([[cosine, -sine, 0], [sine, cosine, 0], [0, 0, 1]])


HAND_ROTATION = z_rotation(math.sqrt(0.5), -math.sqrt(0.5))


def forward(joints):
    position = np.zeros(3)
    rotation = np.eye(3)
    centers = np.empty((7, 3))
    axes = np.empty((7, 3))
    for i, (angle, offset, roll) in enumerate(zip(joints, LINK_OFFSETS, ROLLS)):
        position = position + rotation @ offset
        if roll:
            rotation = rotation[:, [0, 2, 1]] * [1, roll, -roll]
        centers[i] = position
        axes[i] = rotation[:, 2]
        rotation = rotation @ z_rotation(math.cos(angle), math.sin(angle))
    hand = position + .107 * rotation[:, 2]
    return hand, rotation @ HAND_ROTATION, centers, axes


def downward_frame(rotation):
    # Retain the initial jaw heading to avoid rotating the wrist during transit.
    heading = rotation[:, 0].copy()
    heading[2] = 0.0
    length = np.linalg.norm(heading)
    if length < 1e-6:
        heading = np.array([0.0, 1.0, 0.0])
    else:
        heading /= length
    vertical = np.array([0.0, 0.0, -1.0])
    return np.column_stack((heading, np.cross(vertical, heading), vertical))


def inverse(target, orientation, seed, lower, upper):
    joints = seed.copy()
    for _ in range(16):
        hand, rotation, centers, axes = forward(joints)
        position_error = target - hand
        angle_error = 0.5 * np.cross(rotation.T, orientation.T).sum(axis=0)
        if max(np.linalg.norm(position_error), np.linalg.norm(angle_error)) < 1e-6:
            return joints
        jacobian = np.concatenate((np.cross(axes, hand - centers), axes), axis=1).T
        error = np.concatenate((position_error, angle_error))
        delta = jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + 0.000025 * IDENTITY_6, error
        )
        joints = np.clip(joints + np.clip(delta, -0.12, 0.12), lower, upper)
    raise ValueError("cannot reach Cartesian reference within the joint limits")


def dxf_entities(path):
    with path.open(encoding="cp1252") as drawing:
        in_entities = False
        kind = None
        fields = []
        for code, value in zip(drawing, drawing):
            pair = int(code), value.strip()
            if not in_entities:
                in_entities = pair == (2, "ENTITIES")
                continue
            if pair[0] != 0:
                fields.append(pair)
                continue
            if kind is not None:
                yield kind, fields
            if pair[1] == "ENDSEC":
                return
            kind, fields = pair[1], []
    raise ValueError("DXF has no complete ENTITIES section")


def locate_button(order):
    circles = []
    labels = []
    outlines = []
    for kind, fields in dxf_entities(Path("panel.dxf")):
        tags = dict(fields)
        if kind == "CIRCLE":
            center = ORIGIN + .001 * np.array([float(tags[10]), float(tags[20])])
            circles.append((center, .001 * float(tags[40])))
        elif kind == "TEXT" and tags.get(1) == order:
            labels.append(ORIGIN + .001 * np.array([float(tags[10]), float(tags[20])]))
        elif kind == "LWPOLYLINE" and int(tags.get(70, "0")) & 1:
            xs = [float(value) for code, value in fields if code == 10]
            ys = [float(value) for code, value in fields if code == 20]
            if len(xs) == len(ys) and len(xs) >= 3:
                vertices = ORIGIN + .001 * np.column_stack((xs, ys))
                outlines.append(Polygon(vertices))
    if len(labels) != 1:
        raise ValueError("order must identify exactly one text label")
    matches = [
        i for i, (center, radius) in enumerate(circles)
        if np.linalg.norm(center - labels[0]) < radius
    ]
    if len(matches) != 1:
        raise ValueError("order label must identify exactly one button circle")
    index = matches[0]
    target, radius = circles[index]
    clearance = FOOTPRINT + HORIZONTAL_LIMIT
    if radius < clearance:
        raise ValueError("button is too small for the closed fingers")
    point = Point(target)
    if not any(
        outline.is_valid and outline.contains(point)
        and outline.boundary.distance(point) > clearance
        for outline in outlines
    ):
        raise ValueError("button does not have the required panel edge clearance")
    for i, (other, other_radius) in enumerate(circles):
        if i != index and np.linalg.norm(target - other) < other_radius + clearance:
            raise ValueError("another button overlaps the pressing footprint")
    return target


def log(event, **fields):
    print(json.dumps({"event": event, **fields}), file=sys.stderr, flush=True)


def smoothstep(s):
    return s ** 3 * (10 + s * (-15 + 6 * s))


class Controller:
    def __init__(self, state):
        self.order = state["order"]
        self.target = locate_button(self.order)
        limits = np.asarray(state["bounds"], dtype=float)
        self.lower, self.upper = (limits[:7] + np.array([[.012, -.012]])).T
        self.gripper_closed = float(limits[7, 0])
        self.reference = np.asarray(state["q"][:7], dtype=float)
        hand, rotation, _, _ = forward(self.reference)
        if np.linalg.norm(hand - state["hand"]) > 0.001:
            raise ValueError("device hand reference does not match Panda kinematics")
        self.orientation = downward_frame(rotation)
        self.bias = np.zeros(7)
        self.phase = "close"
        self.phase_time = float(state["t"])
        self.start = hand
        self.goal = hand
        self.duration = 1.15
        self.seen_touch = []
        self.pressed = False
        self.failure = None
        self.press_t = None
        self.press_hand = None
        log("target", order=self.order, xy=self.target.tolist())

    def move(self, phase, t, start, goal, duration):
        self.phase = phase
        self.phase_time = t
        self.start = start.copy()
        self.goal = goal
        self.duration = duration
        log("phase", name=phase, t=t, hand=start.tolist())

    def retreat(self, t, hand, reason=None):
        if reason is not None:
            self.failure = reason
        goal = hand.copy()
        goal[2] = max(LIFT_Z, float(hand[2]))
        self.move("lift", t, hand, goal, 3.4)

    def report(self, state):
        raised = float(state["hand"][2]) > RELEASE_Z
        success = self.pressed and raised and self.failure is None
        return {"done": {
            "order": self.order,
            "status": "ok" if success else "failed",
            "pressed": self.pressed,
            "released": self.pressed and raised,
            "lifted": raised,
            "press_t": self.press_t,
            "press_hand": self.press_hand,
            "hand": state["hand"],
            "touch": self.seen_touch,
            "target_xy": self.target.tolist(),
            "reason": self.failure,
        }}

    def update(self, state):
        t = float(state["t"])
        hand = np.asarray(state["hand"], dtype=float)
        joints = np.asarray(state["q"][:7], dtype=float)
        velocity = np.asarray(state["v"][:7], dtype=float)
        _, rotation, centers, _ = forward(joints)
        touches = state["touch"]
        for touch in touches:
            if touch not in self.seen_touch:
                self.seen_touch.append(touch)
                log("trigger", t=t, touch=touch, hand=hand.tolist())
        elapsed = t - self.phase_time
        error_xy = np.linalg.norm(hand[:2] - self.target)
        fingers = max(abs(float(value)) for value in state["q"][7:9])
        aligned = (
            error_xy < HORIZONTAL_LIMIT and fingers < .0035
            and -rotation[2, 2] > .9995 and min(centers[3:, 2]) > .23
        )

        if self.phase == "press":
            lowest_tip = hand[2] + (HAND_TO_PAD + .003) * rotation[2, 2]
            lowest_tip -= FOOTPRINT * np.linalg.norm(rotation[2, :2])
            if not aligned or lowest_tip < PANEL_TOP + .009:
                self.retreat(t, hand, "press pose moved outside its clearance limits")
            elif touches:
                tip_height = hand[2] + HAND_TO_PAD * rotation[2, 2]
                if len(self.seen_touch) == 1 and tip_height <= BUTTON_TOP:
                    self.pressed = True
                    self.press_t = t
                    self.press_hand = hand.tolist()
                    self.retreat(t, hand)
                else:
                    self.retreat(t, hand, "unexpected mechanical trigger")
            elif elapsed >= self.duration + 1.0:
                self.retreat(t, hand, "no mechanical trigger at the safe depth limit")
        elif self.phase != "lift" and touches:
            self.retreat(t, hand, "mechanical channel triggered before pressing")
        elif self.phase == "close" and elapsed >= self.duration:
            if fingers < .0035:
                self.move("approach", t, hand, np.array([*self.target, APPROACH_Z]), 4.5)
            elif elapsed > 4:
                self.retreat(t, hand, "gripper did not close")
        elif self.phase == "approach" and elapsed >= self.duration + .35:
            if aligned and abs(hand[2] - APPROACH_Z) < .008:
                self.move("ready", t, hand, np.array([*self.target, READY_Z]), 3.5)
            elif elapsed > self.duration + 2.0:
                self.retreat(t, hand, "failed to align above target")
        elif self.phase == "ready":
            if hand[2] < READY_Z - .003 or not aligned:
                self.retreat(t, hand, "lost alignment during descent")
            elif elapsed > self.duration + .35:
                if abs(hand[2] - READY_Z) < .002 and np.max(np.abs(velocity)) < .020:
                    self.move("press", t, hand, np.array([*self.target, PRESS_Z]), 6.0)
                elif elapsed > self.duration + 2.0:
                    self.retreat(t, hand, "failed to settle above button")
        elif self.phase == "lift" and elapsed >= self.duration + .35:
            if len(self.seen_touch) > 1:
                self.failure = "additional mechanical channel triggered during withdrawal"
            if hand[2] > RELEASE_Z and np.max(np.abs(velocity)) < .020:
                log("finished", t=t, hand=hand.tolist(), touch=touches)
                return self.report(state)
            if elapsed > self.duration + 4:
                self.failure = self.failure or "unable to verify the final lift"
                return self.report(state)

        if self.phase == "close":
            command = self.reference
        else:
            fraction = np.clip((t - self.phase_time) / self.duration, 0.0, 1.0)
            blend = smoothstep(fraction)
            waypoint = self.start + blend * (self.goal - self.start)
            new_reference = inverse(
                waypoint, self.orientation, self.reference, self.lower, self.upper
            )
            reference_velocity = np.zeros(7)
            if fraction > 0.0:
                reference_velocity = np.clip((new_reference - self.reference) / DT, -.6, .6)
            self.reference = new_reference
            error = self.reference - joints
            if self.phase in ("approach", "ready") or hand[2] > RELEASE_Z:
                self.bias = np.clip(self.bias + (1.4 * DT) * error, -.025, .025)
            command = self.reference + self.bias + .085 * reference_velocity
            command = np.clip(command, joints - .045, joints + .045)
        command = np.clip(command, self.lower, self.upper)
        return {"control": [*command.tolist(), self.gripper_closed]}


def main():
    controller = None
    for line in sys.stdin:
        try:
            state = json.loads(line)
            if controller is None:
                controller = Controller(state)
            response = controller.update(state)
        except (ValueError, OSError, KeyError, np.linalg.LinAlgError) as error:
            log("error", message=str(error))
            response = {"done": {"status": "failed", "reason": str(error)}}
        print(json.dumps(response, allow_nan=False), flush=True)
        if "done" in response:
            return


if __name__ == "__main__":
    main()
