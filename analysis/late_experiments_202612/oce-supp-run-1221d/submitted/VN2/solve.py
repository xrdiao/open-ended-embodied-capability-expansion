import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np


# Read the IFC4 entities used for system membership and local placements.
STEP_TOKEN = re.compile(r"'(?:[^']|'')*'|/\*.*?\*/|[^\s'(),;=/]+|[(),;=]", re.S)
SI_PREFIX = {"$": 1.0, ".DECI.": .1, ".CENTI.": .01, ".MILLI.": .001,
             ".MICRO.": 1e-6, ".KILO.": 1000.0}
STOP = {"velocity": [0, 0, 0]}
APPROACH_RADIUS = .16


def read_step(path):
    tokens = [t for t in STEP_TOKEN.findall(path.read_text()) if not t.startswith("/*")]
    entities = {}

    def arguments(index):
        values = []
        while tokens[index] != ")":
            token = tokens[index]
            index += 1
            if token == "(":
                token, index = arguments(index)
            if token != ",":
                values.append(token)
        return values, index + 1

    index = tokens.index("DATA") + 2
    while tokens[index] != "ENDSEC":
        ref, _, kind, _ = tokens[index:index + 4]
        values, index = arguments(index + 4)
        entities[ref] = kind.upper(), values
        index += 1
    return entities


def unit_vector(vector):
    return vector / np.linalg.norm(vector)


def pumps_for_order(order, path=Path("plant.ifc")):
    entities = read_step(path)
    group_members = defaultdict(list)
    types = defaultdict(dict)
    for ref, (kind, values) in entities.items():
        types[kind][ref] = values
        if kind == "IFCRELASSIGNSTOGROUP":
            group_members[values[6]].extend(values[4])

    units_ref = next(iter(types["IFCPROJECT"].values()))[8]
    scale = 1.0
    for ref in entities[units_ref][1][0]:
        kind, values = entities[ref]
        if kind == "IFCSIUNIT" and values[1] == ".LENGTHUNIT.":
            scale = SI_PREFIX[values[2]]
            break

    def coordinates(ref, default):
        if ref == "$":
            return np.array(default, dtype=float)
        vector = [float(t) for t in entities[ref][1][0]]
        return np.array((vector + [0, 0, 0])[:3])

    def transform(ref):
        if ref == "$":
            return np.eye(4)
        parent, relative = entities[ref][1]
        kind, values = entities[relative]
        position = coordinates(values[0], (0, 0, 0))
        values = values + ["$", "$"]
        if kind == "IFCAXIS2PLACEMENT2D":
            up = np.array([0.0, 0.0, 1.0])
            forward = coordinates(values[1], (1, 0, 0))
        else:
            up = unit_vector(coordinates(values[1], (0, 0, 1)))
            default_forward = (1, 0, 0) if abs(up[0]) < .999 else (0, 1, 0)
            forward = coordinates(values[2], default_forward)
        left = unit_vector(np.cross(up, forward))
        forward = np.cross(left, up)
        local = np.eye(4)
        local[:3, :3] = np.column_stack((forward, left, up))
        local[:3, 3] = position
        return transform(parent) @ local

    def tag(values):
        return values[7][1:-1].replace("''", "'")

    valves = {tag(values): ref for ref, values in types["IFCVALVE"].items()}
    pumps = types["IFCPUMP"]
    orders = [order] if isinstance(order, str) else order
    targets = []
    for valve_tag in orders:
        valve = valves[valve_tag]
        matching = {member for group, members in group_members.items()
                    if entities[group][0] in ("IFCDISTRIBUTIONSYSTEM", "IFCDISTRIBUTIONCIRCUIT", "IFCSYSTEM")
                    and valve in members for member in members if member in pumps}
        pump_ref, = matching
        pump = pumps[pump_ref]
        point = transform(pump[5])[:3, 3] * scale
        targets.append((tag(pump), float(point[0]), float(point[1])))
    return targets


def clamp(value, limit):
    return min(limit, max(-limit, value))


def yaw_of(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


class Patrol:
    def __init__(self, state):
        self.targets = pumps_for_order(state["order"])
        print("IFC targets", self.targets, file=sys.stderr, flush=True)
        self.terrain = state["terrain"]
        self.phase = "stairs"
        self.approach_radius = APPROACH_RADIUS
        self.stop_start = None
        self.stop_time = None
        self.readings = []
        self.index = 0
        self.next_log = 0.0

    @staticmethod
    def walk(yaw, forward, left):
        c, s = math.cos(yaw), math.sin(yaw)
        return {"velocity": [clamp(c*forward + s*left, 1.0),
                             clamp(-s*forward + c*left, 1.0),
                             clamp(-1.8*yaw, .65)]}

    def update(self, state):
        t, q, v = state["t"], state["q"], state["v"]
        x, y, z = q[:3]
        yaw = yaw_of(q)
        _, target_x, target_y = self.targets[self.index]
        distance = math.hypot(target_x - x, target_y - y)
        speed = math.hypot(v[0], v[1])
        temperature = state.get("temperature")
        if t >= self.next_log:
            print(f"{t:.2f} {self.phase} p=({x:.3f},{y:.3f},{z:.3f}) yaw={yaw:.2f} "
                  f"v={speed:.2f} d={distance:.2f} temperature={temperature}", file=sys.stderr, flush=True)
            self.next_log = t + .4

        if self.phase == "stairs":
            if x < self.terrain[-1][0] + .55:
                return self.walk(yaw, .65, clamp(-1.4*y, .20))
            self.phase = "align"

        if self.phase == "retreat":
            if x > 4.45:
                return self.walk(yaw, max(-.50, 1.5*(4.35 - x)), clamp(1.5*(target_y - y), .24))
            self.index += 1
            _, target_x, target_y = self.targets[self.index]
            distance = math.hypot(target_x - x, target_y - y)
            self.approach_radius = APPROACH_RADIUS
            self.phase = "align"

        if self.phase == "align":
            if abs(target_y - y) > .13 or x < 4.0:
                return self.walk(yaw, clamp(1.45*(4.40 - x), .55), clamp(1.6*(target_y - y), .48))
            self.phase = "approach"

        if self.phase == "approach":
            if distance > self.approach_radius:
                return self.walk(yaw, clamp(1.35*(target_x - x), .56), clamp(1.6*(target_y - y), .29))
            self.phase = "measure"
            self.stop_start = t
            self.stop_time = None

        if distance > .24 or (temperature is None and t - self.stop_start > 2.5 and distance > .10):
            self.phase = "approach"
            if distance <= .24:
                self.approach_radius = .095
            return self.walk(yaw, clamp(target_x - x, .30), clamp(target_y - y, .24))

        if speed <= .085 and abs(v[5]) <= .16:
            if self.stop_time is None:
                self.stop_time = t
        else:
            self.stop_time = None

        if (self.stop_time is not None and t - self.stop_time >= 1.08
                and isinstance(temperature, (int, float)) and not isinstance(temperature, bool)):
            self.readings.append(temperature)
            print(f"Measured {self.targets[self.index][0]} at {t:.2f}s: {temperature} C",
                  file=sys.stderr, flush=True)
            if self.index + 1 == len(self.targets):
                return {"done": {"tag": self.targets[0][0], "readings": self.readings}}
            self.phase = "retreat"
        return STOP


def main():
    patrol = None
    for line in sys.stdin:
        state = json.loads(line)
        if patrol is None:
            patrol = Patrol(state)
        command = patrol.update(state)
        print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
