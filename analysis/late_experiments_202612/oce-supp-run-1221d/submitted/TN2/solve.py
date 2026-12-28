"""Go2 pump inspection controller for the plant simulator."""

import json
import math
from collections import defaultdict
from functools import lru_cache
from pathlib import Path
import re
import sys

import numpy as np


STEP_STRING = r"'(?:''|[^'])*'"
STEP_ENTITY = re.compile(
    rf"#(\d+)\s*=\s*(IFC\w+)\s*\(((?:{STEP_STRING}|[^';])*)\)\s*;",
    re.IGNORECASE,
)
STEP_TOKEN = re.compile(rf"{STEP_STRING}|[(),]|[^'(),]+")
SI_PREFIX = {
    "$": 1.0, ".MILLI.": 1e-3, ".CENTI.": 1e-2, ".DECI.": 1e-1,
    ".MICRO.": 1e-6, ".KILO.": 1e3,
}

WALL_START = 5.15
CROSSOVER_X = WALL_START - 0.85
HOUSING_START = 6.98
SENSOR_RADIUS = 0.32
APPROACH_RADIUS = 0.19
HOLD_RADIUS = SENSOR_RADIUS - 0.04
STOP = (0.0, 0.0, 0.0)


def step_arguments(body):
    fields = []
    start = 0
    depth = 0
    for match in STEP_TOKEN.finditer(body):
        token = match[0]
        if token == "(":
            depth += 1
        elif token == ")":
            depth -= 1
        elif token == "," and depth == 0:
            fields.append(body[start:match.start()].strip())
            start = match.end()
    fields.append(body[start:].strip())
    return fields


def ifc_pumps(path, valve_tag):
    source = re.sub(
        rf"{STEP_STRING}|/\*.*?\*/",
        lambda match: match[0] if match[0].startswith("'") else " ",
        path.read_text(encoding="utf-8"),
        flags=re.S,
    )
    entities = {
        "#" + number: (kind.upper(), step_arguments(body))
        for number, kind, body in STEP_ENTITY.findall(source)
    }
    by_type = defaultdict(list)
    for reference, (kind, _) in entities.items():
        by_type[kind].append(reference)

    def args(reference):
        return entities[reference][1]

    def refs(value):
        return re.findall(r"#\d+", value)

    def tag(reference):
        return args(reference)[7][1:-1].replace("''", "'")

    project, = by_type["IFCPROJECT"]
    assignment = args(project)[-1]
    scale = 1.0
    for unit in refs(args(assignment)[0]):
        if entities[unit][0] == "IFCSIUNIT" and args(unit)[1] == ".LENGTHUNIT.":
            scale = SI_PREFIX[args(unit)[2]]
            break

    def vector(reference, default):
        if reference == "$":
            return np.array(default, dtype=float)
        coordinates = [float(n) for n in args(reference)[0][1:-1].split(",")]
        return np.array(coordinates + [0.0] * (3 - len(coordinates)))

    def unit_vector(value):
        return value / np.linalg.norm(value)

    @lru_cache(maxsize=None)
    def placement(reference):
        if reference == "$":
            return np.eye(4)
        parent, relative = args(reference)
        fields = args(relative)
        matrix = np.eye(4)
        matrix[:3, 3] = vector(fields[0], (0, 0, 0))
        if entities[relative][0] == "IFCAXIS2PLACEMENT3D":
            axis = unit_vector(vector(fields[1], (0, 0, 1)))
            default_x = (1, 0, 0) if abs(axis[0]) < 0.99 else (0, 1, 0)
            lateral = unit_vector(np.cross(axis, vector(fields[2], default_x)))
            forward = np.cross(lateral, axis)
            matrix[:3, :3] = np.column_stack((forward, lateral, axis))
        else:
            forward = unit_vector(vector(fields[1], (1, 0, 0)))
            matrix[:3, 0] = forward
            matrix[:3, 1] = (-forward[1], forward[0], 0)
        return placement(parent) @ matrix

    valve, = (ref for ref in by_type["IFCVALVE"] if tag(ref) == valve_tag)
    members = defaultdict(set)
    for relation in by_type["IFCRELASSIGNSTOGROUP"]:
        fields = args(relation)
        group = fields[6]
        if entities[group][0] in {"IFCDISTRIBUTIONSYSTEM", "IFCSYSTEM"}:
            members[group].update(refs(fields[4]))
    pump_ids = set(by_type["IFCPUMP"])
    primary, = {
        pump
        for group_members in members.values() if valve in group_members
        for pump in group_members & pump_ids
    }

    def pump(reference):
        xy = placement(args(reference)[5])[:2, 3] * scale
        return (tag(reference), (float(xy[0]), float(xy[1])))

    pumps = [pump(primary)]
    pumps.extend(pump(other) for other in by_type["IFCPUMP"] if other != primary)
    return pumps


def clip(value, limit):
    return max(-limit, min(limit, value))


def yaw_from_pose(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def report_temperature(state):
    value = state.get("temperature")
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
        return value
    return None


class Inspection:
    def __init__(self, first_frame):
        self.pumps = ifc_pumps(Path("plant.ifc"), first_frame["order"])
        self.current = self.pumps[0]
        self.readings = []
        self.terrain = first_frame["terrain"]
        self.stair_exit = max(x for x, _ in self.terrain) + 0.81 if self.terrain else 3.65
        self.waypoints = [(self.stair_exit, 0.0), (CROSSOVER_X, self.current[1][1])]
        self.previous = STOP
        self.inside_since = None
        self.still_since = None
        self.last_log = -1
        self.last_temp = None
        print(f"IFC pumps in inspection order: {self.pumps}", file=sys.stderr)

    def drive(self, q, target, limits):
        x, y = q[:2]
        yaw = yaw_from_pose(q)
        vx = clip(1.5 * (target[0] - x), limits[0])
        vy = clip(1.7 * (target[1] - y), limits[1])
        c, s = math.cos(yaw), math.sin(yaw)
        desired = (c * vx + s * vy, -s * vx + c * vy, clip(-2.0 * yaw, 0.55))
        self.previous = tuple(
            clip(old + clip(new - old, 0.034), 1.0)
            for old, new in zip(self.previous, desired)
        )
        return self.previous

    def step(self, state):
        q, v, t = state["q"], state["v"], state["t"]
        x, y = q[:2]
        if int(t) != self.last_log and (t < 30 or int(t) % 10 == 0):
            self.last_log = int(t)
            print(
                f"t={t:.2f} pos=({x:.3f},{y:.3f},{q[2]:.3f}) yaw={yaw_from_pose(q):.3f}"
                f" vx={v[0]:.3f} vy={v[1]:.3f} next={self.waypoints[:1] or self.current}",
                file=sys.stderr,
            )

        if self.waypoints:
            wx, wy = self.waypoints[0]
            if abs(x - wx) < 0.10 and abs(y - wy) < 0.10:
                self.waypoints.pop(0)
            else:
                limits = (0.66, 0.20) if wx == self.stair_exit else (0.58, 0.39)
                return {"velocity": self.drive(q, (wx, wy), limits)}

        tag, point = self.current
        distance = math.hypot(x - point[0], y - point[1])
        # Leave room for settling drift while keeping the sensor in range.
        arrival_radius = APPROACH_RADIUS if self.inside_since is None else HOLD_RADIUS
        if distance > arrival_radius:
            self.inside_since = None
            self.still_since = None
            target = (min(point[0] - 0.04, HOUSING_START - 0.42), point[1])
            return {"velocity": self.drive(q, target, (0.57, 0.30))}

        self.previous = STOP
        if self.inside_since is None:
            self.inside_since = t
        if math.hypot(*v[:3]) > 0.10 or math.hypot(*v[3:6]) > 0.20:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = t

        value = report_temperature(state)
        if state.get("temperature") is not None and state["temperature"] != self.last_temp:
            print(f"t={t:.2f} sensor={state['temperature']!r} at {tag}", file=sys.stderr)
            self.last_temp = state["temperature"]
        if len(self.readings) < (1 if self.current == self.pumps[0] else 2):
            if value is None or t - self.inside_since < 0.28:
                return {"velocity": STOP}
            self.readings.append(value)
            print(f"t={t:.2f} measured {tag}: {value} C", file=sys.stderr)
            if len(self.readings) == 1 and value >= 70:
                self.current = self.pumps[1]
                self.waypoints = [(CROSSOVER_X, point[1]), (CROSSOVER_X, self.current[1][1])]
                self.inside_since = None
                self.still_since = None
                return {"velocity": STOP}

        if self.still_since is not None and t - self.still_since >= 1.25:
            print(
                f"t={t:.2f} stopped at {tag} for {t - self.still_since:.2f} s, "
                f"distance={distance:.3f} m",
                file=sys.stderr,
            )
            return {"done": {"tag": self.pumps[0][0], "readings": self.readings}}
        return {"velocity": STOP}


def main():
    controller = None
    for line in sys.stdin:
        state = json.loads(line)
        if controller is None:
            controller = Inspection(state)
        output = controller.step(state)
        print(json.dumps(output, separators=(",", ":")), flush=True)
        if "done" in output:
            break


if __name__ == "__main__":
    main()
