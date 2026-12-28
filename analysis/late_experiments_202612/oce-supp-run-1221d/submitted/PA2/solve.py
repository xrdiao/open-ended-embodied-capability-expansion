import json
import math
import sys
from pathlib import Path

import numpy as np


# Link frames and finger dimensions from MuJoCo Menagerie's Franka Panda model.
# https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_emika_panda
LINK_OFFSETS = np.array([
    [0, 0, 0.333], [0, 0, 0], [0, -0.316, 0], [0.0825, 0, 0],
    [-0.0825, 0.384, 0], [0, 0, 0], [0.088, 0, 0],
])
QUARTER_TURNS = [0, -1, 1, 1, -1, 1, 1]
HAND_OFFSET = 0.107
FINGER_REACH = 0.0584 + 0.053858
LINK_MASSES = np.array([4.970684, 0.646926, 3.228604, 3.587895,
                        1.225946, 1.666555, 0.735522])
LINK_CENTERS = np.array([
    [0.003875, 0.002081, -0.04762], [-0.003141, -0.02872, 0.003495],
    [0.027518, 0.039252, -0.066502], [-0.05317, 0.104419, 0.027454],
    [-0.011953, 0.041065, -0.038437], [0.060149, -0.014117, -0.010517],
    [0.010517, -0.004252, 0.061597],
])
ACTUATOR_GAINS = np.array([4500., 4500., 3500., 3500., 2000., 2000., 2000.])
BUTTON_TOP = 0.121
PANEL_TOP = 0.090
READY_HEIGHT = BUTTON_TOP + FINGER_REACH + 0.010
PRESS_LIMIT = PANEL_TOP + FINGER_REACH + 0.013
LIFT_HEIGHT = 0.310
DOWNWARD = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])


def drawing_entities(path):
    lines = path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
    section = False
    kind = None
    fields = {}
    for code, value in zip(lines[::2], lines[1::2]):
        code = int(code)
        value = value.strip()
        if not section:
            section = code == 2 and value == "ENTITIES"
        elif code == 0:
            if kind:
                yield kind, fields
            if value == "ENDSEC":
                return
            kind, fields = value, {}
        else:
            fields.setdefault(code, value)


def find_button(order):
    for path in (Path("panel.dxf"), Path("/input/panel.dxf"), Path("/scene/panel.dxf")):
        if path.is_file():
            break
    else:
        raise FileNotFoundError(f"panel.dxf missing from {Path.cwd()}")
    circles = []
    labels = []
    for kind, fields in drawing_entities(path):
        if kind == "CIRCLE":
            circles.append((float(fields[10]), float(fields[20]), float(fields[40])))
        elif kind in ("TEXT", "MTEXT") and fields.get(1) == order:
            labels.append((float(fields[10]), float(fields[20])))
    if len(labels) != 1 or not circles:
        raise ValueError(f"Cannot uniquely locate label {order!r}")
    lx, ly = labels[0]
    x, y, radius = min(circles, key=lambda c: math.hypot(c[0] - lx, c[1] - ly))
    if math.hypot(x - lx, y - ly) > radius:
        raise ValueError(f"Label {order!r} is outside its nearest circle")
    return np.array([0.44 + x / 1000, y / 1000])


def rotation_z(c, s):
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


HAND_ROTATION = rotation_z(math.sqrt(0.5), -math.sqrt(0.5))


def arm_frames(q):
    origin = np.zeros(3)
    rotation = np.eye(3)
    joint_origins = np.empty((7, 3))
    link_rotations = np.empty((7, 3, 3))
    for i, (offset, turn) in enumerate(zip(LINK_OFFSETS, QUARTER_TURNS)):
        origin += rotation @ offset
        if turn:
            rotation = np.column_stack((rotation[:, 0], turn * rotation[:, 2],
                                        -turn * rotation[:, 1]))
        joint_origins[i] = origin
        rotation = rotation @ rotation_z(math.cos(q[i]), math.sin(q[i]))
        link_rotations[i] = rotation
    return joint_origins, link_rotations


def kinematics(q):
    joint_origins, rotations = arm_frames(q)
    joint_axes = rotations[:, :, 2]
    hand = joint_origins[-1] + HAND_OFFSET * joint_axes[-1]
    jacobian = np.vstack((np.cross(joint_axes, hand - joint_origins).T, joint_axes.T))
    return hand, rotations[-1] @ HAND_ROTATION, jacobian


def gravity_offset(q):
    origins, rotations = arm_frames(q)
    centers = origins + np.einsum("ijk,ik->ij", rotations, LINK_CENTERS)
    hand = origins[-1] + HAND_OFFSET * rotations[-1, :, 2]
    hand_rotation = rotations[-1] @ HAND_ROTATION
    hand_center = hand + hand_rotation @ [-0.01, 0, 0.03]
    finger_center = hand + 0.0584 * hand_rotation[:, 2]
    wrist_moment = 0.73 * hand_center + 0.03 * finger_center
    downstream_moment = np.cumsum((LINK_MASSES[:, None] * centers)[::-1], axis=0)[::-1]
    downstream_mass = np.cumsum(LINK_MASSES[::-1])[::-1] + 0.76
    lever = downstream_moment + wrist_moment - downstream_mass[:, None] * origins
    axis = rotations[:, :, 2]
    position_gradient = axis[:, 0] * lever[:, 1] - axis[:, 1] * lever[:, 0]
    return 9.81 * position_gradient / ACTUATOR_GAINS


def solve_pose(seed, target, limits):
    q = seed.copy()
    for _ in range(45):
        hand, rotation, jacobian = kinematics(q)
        position_error = target - hand
        rotation_error = np.cross(rotation.T, DOWNWARD.T).sum(axis=0) * 0.5
        if np.linalg.norm(position_error) < 0.000015 and np.linalg.norm(rotation_error) < 0.00015:
            return q
        error = np.concatenate((position_error, 0.25 * rotation_error))
        jacobian[3:] *= 0.25
        update = jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + 0.008**2 * np.eye(6), error
        )
        q = np.clip(q + np.clip(update, -0.16, 0.16), limits[:, 0], limits[:, 1])
    raise ValueError(f"Unreachable hand position {target.tolist()}")


class Motion:
    def __init__(self, start, end, t, seconds):
        self.start = np.array(start)
        self.end = np.array(end)
        self.t = t
        self.seconds = seconds

    def at(self, t):
        u = min(1., max(0., (t - self.t) / self.seconds))
        blend = u**3 * (10 + u * (-15 + 6 * u))
        return self.start + blend * (self.end - self.start)

    def finished(self, t):
        return t >= self.t + self.seconds


class PressController:
    def __init__(self, state):
        self.order = state["order"]
        self.xy = find_button(self.order)
        self.q_cmd = np.array(state["q"][:7])
        self.limits = np.array(state["bounds"][:7])
        self.offset = np.array(state["hand"]) - kinematics(self.q_cmd)[0]
        self.phase = "transit"
        self.touched = []
        self.trigger_time = None
        self.trigger_hand = None
        self.reason = None
        hand = np.array(state["hand"])
        self.motion = Motion(hand, self.above(max(hand[2], 0.32)), state["t"], 2.8)
        print(f"Order {self.order} at {self.xy.tolist()}, frame offset {self.offset.tolist()}",
              file=sys.stderr, flush=True)

    def above(self, z):
        return np.array([self.xy[0], self.xy[1], z])

    def transition(self, phase, end, state, seconds):
        self.phase = phase
        self.motion = Motion(state["hand"], end, state["t"], seconds)
        print(f'{state["t"]:.2f} {phase} hand={state["hand"]} touch={state["touch"]}',
              file=sys.stderr, flush=True)

    def lift(self, state, reason):
        x, y, z = state["hand"]
        self.reason = reason
        self.transition("lift", [x, y, max(LIFT_HEIGHT, z)], state, 1.7)

    def command(self, state):
        t = state["t"]
        hand = np.array(state["hand"])
        finished = self.motion.finished(t)
        lateral_error = np.linalg.norm(hand[:2] - self.xy)
        for channel in state["touch"]:
            if channel not in self.touched:
                self.touched.append(channel)

        if self.phase != "lift" and self.touched:
            if self.phase == "press" and lateral_error < 0.012 and len(self.touched) == 1:
                self.trigger_time = t
                self.trigger_hand = hand.tolist()
                self.lift(state, "button triggered")
            else:
                self.lift(state, "unexpected contact")
        elif self.phase == "transit" and finished:
            duration = max(2., (hand[2] - READY_HEIGHT) / 0.10)
            self.transition("approach", self.above(READY_HEIGHT), state, duration)
        elif self.phase == "approach" and finished:
            settled = (lateral_error < 0.003 and abs(hand[2] - READY_HEIGHT) < 0.004
                       and max(state["q"][7:9]) < 0.002
                       and max(abs(v) for v in state["v"][:7]) < 0.05)
            if settled:
                self.transition("press", self.above(PRESS_LIMIT), state, 5.0)
            elif t > self.motion.t + self.motion.seconds + 2.0:
                self.lift(state, "approach did not settle")
        elif self.phase == "press":
            if lateral_error > 0.010:
                self.lift(state, "hand deviated from the button")
            elif t > self.motion.t + self.motion.seconds + 0.6:
                self.lift(state, "travel limit reached without a trigger")
        elif self.phase == "lift" and finished:
            above_panel = hand[2] > 0.24
            if above_panel or t > self.motion.t + self.motion.seconds + 2.0:
                return {"done": {
                    "order": self.order,
                    "button_xy_m": self.xy.tolist(),
                    "touch": self.touched,
                    "pressed": self.trigger_time is not None and len(self.touched) == 1,
                    "trigger_time_s": self.trigger_time,
                    "trigger_hand_m": self.trigger_hand,
                    "released": bool(above_panel),
                    "hand_z_m": float(hand[2]),
                    "result": self.reason if above_panel else "lift did not clear panel",
                }}

        desired = self.motion.at(t) - self.offset
        self.q_cmd = solve_pose(self.q_cmd, desired, self.limits)
        command = self.q_cmd + gravity_offset(self.q_cmd)
        return {"control": [*np.clip(command, self.limits[:, 0], self.limits[:, 1]).tolist(), 0.]}


def main():
    controller = None
    for line in sys.stdin:
        state = json.loads(line)
        try:
            if controller is None:
                controller = PressController(state)
            command = controller.command(state)
        except (OSError, ValueError) as error:
            print(str(error), file=sys.stderr, flush=True)
            command = {"done": {"error": str(error)}}
        print(json.dumps(command, allow_nan=False), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
