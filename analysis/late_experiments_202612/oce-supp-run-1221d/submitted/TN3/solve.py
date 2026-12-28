import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np


ENTITY = re.compile(
    r"#(\d+)\s*=\s*(\w+)\s*\(((?:'[^']*(?:''[^']*)*'|[^';])*)\)\s*;",
    re.DOTALL,
)
TOKEN = re.compile(r"'(?:[^']|'')*'|#\d+|[(),]|[^\s(),']+")
LENGTH_PREFIX = {"$": 1.0, ".MILLI.": 0.001, ".CENTI.": 0.01, ".DECI.": 0.1}
STOP = {"velocity": [0, 0, 0]}


def log(*values):
    print(*values, file=sys.stderr, flush=True)


def read_ifc(path):
    text = path.read_text(encoding="utf-8")
    # Preserve quoted strings when stripping STEP comments.
    text = re.sub(r"'(?:[^']|'')*'|/\*.*?\*/", lambda m: m[0] if m[0][0] == "'" else " ", text, flags=re.S)
    entities = {}
    by_type = defaultdict(list)
    for match in ENTITY.finditer(text):
        number, kind, arguments = match.groups()
        ref = "#" + number
        stack = [[]]
        for token in TOKEN.findall(arguments):
            if token == "(":
                group = []
                stack[-1].append(group)
                stack.append(group)
            elif token == ")":
                stack.pop()
            elif token != ",":
                stack[-1].append(token)
        entities[ref] = stack[0]
        by_type[kind.upper()].append(ref)
    return entities, by_type


def pumps_for_order(path, order):
    entities, by_type = read_ifc(path)

    def tag(reference):
        return entities[reference][7][1:-1].replace("''", "'")

    valve, = (ref for ref in by_type["IFCVALVE"] if tag(ref) == order)
    members = defaultdict(set)
    for ref in by_type["IFCRELASSIGNSTOGROUP"]:
        fields = entities[ref]
        members[fields[6]].update(fields[4])
    systems = set(by_type["IFCDISTRIBUTIONSYSTEM"] + by_type["IFCSYSTEM"])
    primary, = set(by_type["IFCPUMP"]).intersection(
        unit for system in systems if valve in members[system] for unit in members[system]
    )

    project = entities[by_type["IFCPROJECT"][0]]
    units = entities[project[8]][0]
    length, = (entities[unit] for unit in units if entities[unit][1] == ".LENGTHUNIT.")
    scale = LENGTH_PREFIX[length[2]]

    def vector(reference, default):
        if reference == "$":
            return np.array(default, dtype=float)
        return np.array([float(x) for x in entities[reference][0]], dtype=float)

    def axis_placement(reference):
        location, *directions = entities[reference]
        position = vector(location, (0, 0, 0))
        transform = np.eye(4)
        if len(position) == 2:
            x_axis = vector(directions[0], (1, 0))
            x_axis /= np.linalg.norm(x_axis)
            transform[:2, :2] = ((x_axis[0], -x_axis[1]), (x_axis[1], x_axis[0]))
            transform[:2, 3] = position
        else:
            z_axis = vector(directions[0], (0, 0, 1))
            x_axis = vector(directions[1], (1, 0, 0))
            z_axis /= np.linalg.norm(z_axis)
            x_axis -= z_axis * np.dot(x_axis, z_axis)
            x_axis /= np.linalg.norm(x_axis)
            transform[:3, :3] = np.column_stack((x_axis, np.cross(z_axis, x_axis), z_axis))
            transform[:3, 3] = position
        return transform

    def world_position(reference):
        transform = np.eye(4)
        while reference != "$":
            reference, relative = entities[reference]
            transform = axis_placement(relative) @ transform
        return tuple(float(value) for value in transform[:3, 3] * scale)

    ordered = [primary] + [ref for ref in by_type["IFCPUMP"] if ref != primary]
    return [(tag(ref), world_position(entities[ref][5])) for ref in ordered]


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Inspection:
    def __init__(self, state):
        self.pumps = pumps_for_order(Path("plant.ifc"), state["order"])
        self.stair_end = state["terrain"][-1][0]
        self.index = 0
        self.readings = []
        self.next_log = 0.0
        self.align_x = 4.38
        self.plan_visit(state)
        log("Order and pumps:", state["order"], self.pumps, "Terrain:", state["terrain"])

    def plan_visit(self, state):
        x, y, _ = self.pumps[self.index][1]
        self.sensor_goal = (min(x - 0.10, 6.46), y)
        self.route = [(self.align_x, state["q"][1]), (self.align_x, y), self.sensor_goal]
        self.waypoint = 0
        self.stopped_at = None
        self.measured = False

    def step(self, state):
        t = state["t"]
        x, y, z = state["q"][:3]
        vx, vy = state["v"][:2]
        yaw = yaw_of(state["q"])
        if t >= self.next_log:
            log(f"t={t:.2f} waypoint={self.waypoint} pos=({x:.3f},{y:.3f},{z:.3f}) "
                f"yaw={yaw:.3f} vel=({vx:.3f},{vy:.3f}) temperature={state.get('temperature')!r}")
            self.next_log = t + 4.0

        goal_x, goal_y = self.route[self.waypoint]
        dx, dy = goal_x - x, goal_y - y
        distance = math.hypot(dx, dy)
        final = self.waypoint == len(self.route) - 1
        if not final and distance < 0.12:
            self.waypoint += 1
            return STOP

        speed = math.hypot(vx, vy)
        pump_x, pump_y, _ = self.pumps[self.index][1]
        detector_distance = math.hypot(pump_x - x, pump_y - y)
        stop_radius = 0.29 if self.stopped_at is not None else 0.23
        if final and detector_distance <= stop_radius:
            if self.stopped_at is None:
                self.stopped_at = t
            if speed > 0.08 or abs(state["v"][5]) > 0.20:
                self.stopped_at = t
            temperature = state.get("temperature")
            if isinstance(temperature, (int, float)) and not self.measured:
                self.readings.append(temperature)
                self.measured = True
                log(f"t={t:.2f} measured {self.pumps[self.index][0]}: {temperature} C")

            if self.measured and t - self.stopped_at >= 1.4:
                if self.index == 0 and self.readings[0] >= 70 and len(self.pumps) > 1:
                    self.index += 1
                    self.plan_visit(state)
                    return STOP
                report = {"tag": self.pumps[0][0], "readings": self.readings}
                log("Completed:", report)
                return {"done": report}
            return STOP

        self.stopped_at = None
        max_x = 0.65 if x < self.stair_end + 0.45 else (0.55 if final else 0.75)
        world_x = clamp(1.65 * dx, max_x)
        world_y = clamp(1.65 * dy, 0.45)
        c, s = math.cos(yaw), math.sin(yaw)
        return {"velocity": [c * world_x + s * world_y, -s * world_x + c * world_y, clamp(-2.5 * yaw, 0.8)]}


def main():
    inspection = None
    for line in sys.stdin:
        state = json.loads(line)
        if inspection is None:
            inspection = Inspection(state)
        command = inspection.step(state)
        print(json.dumps(command, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
