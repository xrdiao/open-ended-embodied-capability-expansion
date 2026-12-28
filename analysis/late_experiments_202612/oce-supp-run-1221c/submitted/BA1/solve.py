import functools
import json
import math
from pathlib import Path
import re
import sys

import numpy as np


CROSSOVER_X = 4.5
APPROACH_X_LIMIT = 6.55


def log(*values):
    print(*values, file=sys.stderr, flush=True)


def emit(command):
    print(json.dumps(command, allow_nan=False, separators=(",", ":")), flush=True)


def read_step(path):
    # The tokenizer keeps delimiters within quoted STEP strings opaque.
    tokens = re.findall(
        r"'(?:''|[^'])*'|/\*.*?\*/|#[0-9]+|[(),=;]|[^\s(),=;']+",
        path.read_text(encoding="utf-8"), re.S,
    )
    entities = {}
    index = 0

    def aggregate():
        nonlocal index
        values = []
        while True:
            token = tokens[index]
            index += 1
            if token == ")":
                return values
            if token == "(":
                values.append(aggregate())
            elif token == "," or token.startswith("/*"):
                continue
            elif token.startswith("'"):
                values.append(token[1:-1].replace("''", "'"))
            elif token == "$" or token == "*":
                values.append(None)
            else:
                try:
                    values.append(float(token))
                except ValueError:
                    values.append(token)

    while index + 3 < len(tokens):
        label, equal, kind, opening = tokens[index:index + 4]
        if label.startswith("#") and equal == "=" and opening == "(":
            index += 4
            entities[label] = kind.upper(), aggregate()
        else:
            index += 1
    return entities


def unit_vector(vector):
    return vector / np.linalg.norm(vector)


def resolve_pumps(order, path=Path("plant.ifc")):
    entities = read_step(path)
    system_names = [order] if isinstance(order, str) else order
    systems = {data[2]: label for label, (kind, data) in entities.items()
               if kind in {"IFCSYSTEM", "IFCDISTRIBUTIONSYSTEM"}}
    members = {}
    for kind, data in entities.values():
        if kind == "IFCRELASSIGNSTOGROUP":
            members.setdefault(data[6], []).extend(data[4])

    prefixes = dict(EXA=18, PETA=15, TERA=12, GIGA=9, MEGA=6, KILO=3,
                    HECTO=2, DECA=1, DECI=-1, CENTI=-2, MILLI=-3,
                    MICRO=-6, NANO=-9, PICO=-12, FEMTO=-15, ATTO=-18)
    unit_refs = next(data[-1] for kind, data in entities.values() if kind == "IFCPROJECT")
    length_factor = 1.0
    for label in entities[unit_refs][1][0]:
        kind, data = entities[label]
        if kind == "IFCSIUNIT" and data[1] == ".LENGTHUNIT." and data[3] == ".METRE.":
            length_factor = 10.0 ** prefixes[data[2].strip(".")] if data[2] else 1.0
            break

    def coordinates(label, default):
        if label is None:
            return np.array(default, dtype=float)
        values = entities[label][1][0]
        return np.array((values + [0.0] * 3)[:3])

    @functools.lru_cache(maxsize=None)
    def placement(label):
        if label is None:
            return np.eye(4)
        kind, (parent, relative) = entities[label]
        if kind != "IFCLOCALPLACEMENT":
            raise ValueError(f"Unsupported placement {kind}")
        kind, axis = entities[relative]
        if kind == "IFCAXIS2PLACEMENT3D":
            origin, up, forward = axis
        elif kind == "IFCAXIS2PLACEMENT2D":
            origin, forward = axis
            up = None
        else:
            raise ValueError(f"Unsupported axis placement {kind}")
        z = unit_vector(coordinates(up, [0.0, 0.0, 1.0]))
        x = coordinates(forward, [1.0, 0.0, 0.0])
        if forward is None and abs(z[0]) > 0.99:
            x = np.array([0.0, 1.0, 0.0])
        y = unit_vector(np.cross(z, x))
        x = np.cross(y, z)
        transform = np.eye(4)
        transform[:3, :3] = np.column_stack((x, y, z))
        transform[:3, 3] = coordinates(origin, [0.0, 0.0, 0.0]) * length_factor
        return placement(parent) @ transform

    pumps = []
    for name in system_names:
        (pump,) = (entities[label][1] for label in members[systems[name]]
                   if entities[label][0] == "IFCPUMP")
        position = placement(pump[5])[:3, 3]
        pumps.append((pump[7], position))
    return pumps


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_from_quat(q):
    w, x, y, z = q
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


class Mission:
    def __init__(self, frame):
        self.pumps = resolve_pumps(frame["order"])
        log("Order targets:", self.pumps)
        self.readings = []
        self.route = []
        last_riser = max((x for x, _ in frame["terrain"]), default=None)
        # Finish the climb before moving sideways. Cross between lanes only
        # in the open area before the divider begins at x=5.15.
        for i, (_, pos) in enumerate(self.pumps):
            x, y = map(float, pos[:2])
            if i == 0 and last_riser is not None:
                self.route.append((last_riser + 0.74, 0.0, None))
            if i and self.pumps[i-1][1][1] * y < 0:
                self.route.append((CROSSOVER_X, float(self.pumps[i - 1][1][1]), None))
            self.route.append((CROSSOVER_X, y, None))
            self.route.append((min(x, APPROACH_X_LIMIT), y, i))
        self.next_point = 0
        self.hold_pose = None
        self.hold_since = None
        self.last_log = -2.0

    def report(self):
        return {"done": {"tag": self.pumps[0][0], "readings": self.readings}}

    def hold(self, frame, pump):
        t = frame["t"]
        pose = frame["q"][:7]
        if self.hold_pose is None or not self.pose_is_stable(pose):
            self.hold_pose = pose
            self.hold_since = t

        temperature = frame.get("temperature")
        if (t - self.hold_since >= 1.30
                and type(temperature) in (int, float)
                and math.isfinite(temperature)
                and math.hypot(*frame["v"][:3]) < 0.08
                and math.hypot(*frame["v"][3:6]) < 0.25):
            log(f"Measured {self.pumps[pump][0]} at t={t:.2f}: "
                f"{temperature} C, stationary for {t - self.hold_since:.2f} s")
            self.readings.append(temperature)
            if pump == len(self.pumps) - 1:
                return self.report()
            self.next_point += 1
            self.hold_pose = None
        return {"velocity": [0, 0, 0]}

    def pose_is_stable(self, pose):
        delta = math.dist(pose[:3], self.hold_pose[:3])
        quat_dot = sum(a*b for a, b in zip(pose[3:7], self.hold_pose[3:7]))
        return delta <= 0.018 and abs(quat_dot) >= math.cos(0.07 / 2)

    def step(self, frame):
        t = frame["t"]
        x, y, z = frame["q"][:3]
        yaw = yaw_from_quat(frame["q"][3:7])
        tx, ty, pump = self.route[self.next_point]
        dx, dy = tx-x, ty-y
        distance = math.hypot(dx, dy)
        if t >= self.last_log + 2.0:
            self.last_log = t
            log(f"t={t:.2f} pose=({x:.3f},{y:.3f},{z:.3f}) "
                f"target=({tx:.3f},{ty:.3f}) temperature={frame.get('temperature')}")
        if t >= 149.8:
            log(f"Time limit approaching after {len(self.readings)} successful measurements")
            return self.report()
        if pump is None and distance < 0.14:
            self.next_point += 1
            return {"velocity": [0, 0, 0]}

        if pump is not None:
            sensor_distance = math.dist((x, y), self.pumps[pump][1][:2])
            # Once braking, keep issuing zero velocity if we remain in range.
            # This avoids restarting the gait due to small standing motions.
            if sensor_distance < 0.29 and (self.hold_pose is not None or distance < 0.16):
                return self.hold(frame, pump)
            self.hold_pose = None

        vx = clamp(dx * 1.5, 0.45)
        vy = clamp(dy * 1.5, 0.34)
        c, s = math.cos(yaw), math.sin(yaw)
        return {"velocity": [c*vx+s*vy, -s*vx+c*vy, clamp(-1.8*yaw, 0.6)]}


def main():
    mission = None
    for line in sys.stdin:
        frame = json.loads(line)
        if mission is None:
            mission = Mission(frame)
        command = mission.step(frame)
        if "done" in command:
            log("Report", json.dumps(command["done"], ensure_ascii=False))
        emit(command)
        if "done" in command:
            return


if __name__ == "__main__":
    main()
