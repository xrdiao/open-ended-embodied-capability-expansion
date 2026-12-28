"""Resolve the IFC work order and run the Go2 temperature inspection."""
import json
import math
import re
import sys
from collections import defaultdict
from functools import lru_cache
from pathlib import Path


# The STEP records in plant.ifc use these IFC4 entities and attributes.
STEP_RECORD = re.compile(
    r"#(\d+)\s*=\s*(\w+)\s*\(((?:'[^']*(?:''[^']*)*'|[^';])*)\)\s*;",
    re.IGNORECASE,
)
QUOTED = re.compile(r"'(?:[^']|'')*'")
IFC_PREFIX = {
    "$": 1.0, ".MILLI.": 1e-3, ".CENTI.": 1e-2, ".DECI.": 1e-1,
    ".MICRO.": 1e-6, ".KILO.": 1e3,
}
ZERO = {"velocity": [0.0, 0.0, 0.0]}
DIVIDER_START = 5.15
HOUSING_START = 6.98
SENSOR_RADIUS = 0.32
PARK_TOLERANCE = 0.115


def split_fields(record):
    fields = []
    start = depth = offset = 0
    while offset < len(record):
        char = record[offset]
        if char == "'":
            offset = QUOTED.match(record, offset).end()
            continue
        if char == "(":
            depth += 1
        elif char == ")":
            depth -= 1
        elif char == "," and depth == 0:
            fields.append(record[start:offset].strip())
            start = offset + 1
        offset += 1
    fields.append(record[start:].strip())
    return fields


def cartesian_product(axes, point):
    return tuple(sum(axis[i] * p for axis, p in zip(axes, point)) for i in range(3))


def cross(a, b):
    ax, ay, az = a
    bx, by, bz = b
    return ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx


def normalize(vector):
    length = math.hypot(*vector)
    return tuple(value / length for value in vector)


def resolve_work_order(order, filename="plant.ifc"):
    contents = Path(filename).read_text(encoding="utf-8")
    entities = {
        "#" + ident: (kind.upper(), split_fields(args))
        for ident, kind, args in STEP_RECORD.findall(contents)
    }
    projects = [args for kind, args in entities.values() if kind == "IFCPROJECT"]
    (unit_assignment,) = entities[projects[0][8]][1]
    for ref in re.findall(r"#\d+", unit_assignment):
        kind, args = entities[ref]
        if kind == "IFCSIUNIT" and args[1] == ".LENGTHUNIT.":
            scale = IFC_PREFIX[args[2]]
            break
    else:
        raise ValueError("Missing IFC project length unit")

    def vector(ref):
        (values,) = entities[ref][1]
        coordinates = tuple(float(value) for value in values[1:-1].split(","))
        return coordinates + (0.0,) * (3 - len(coordinates))

    @lru_cache(maxsize=None)
    def placement(ref):
        _, (parent, relative) = entities[ref]
        kind, args = entities[relative]
        origin = vector(args[0])
        if kind == "IFCAXIS2PLACEMENT2D":
            z_axis = (0.0, 0.0, 1.0)
            x_hint = vector(args[1]) if args[1] != "$" else (1.0, 0.0, 0.0)
        else:
            z_axis = normalize(vector(args[1])) if args[1] != "$" else (0.0, 0.0, 1.0)
            x_hint = vector(args[2]) if args[2] != "$" else (1.0, 0.0, 0.0)
        y_axis = normalize(cross(z_axis, x_hint))
        axes = (cross(y_axis, z_axis), y_axis, z_axis)
        if parent != "$":
            parent_origin, parent_axes = placement(parent)
            rotated = cartesian_product(parent_axes, origin)
            origin = tuple(a + b for a, b in zip(parent_origin, rotated))
            axes = tuple(cartesian_product(parent_axes, axis) for axis in axes)
        return origin, axes

    def tag(args):
        return args[7][1:-1].replace("''", "'")

    groups = defaultdict(set)
    valves = {}
    for ref, (kind, args) in entities.items():
        if kind == "IFCVALVE":
            valves[tag(args)] = ref
        elif kind == "IFCRELASSIGNSTOGROUP":
            if entities[args[6]][0] in ("IFCDISTRIBUTIONSYSTEM", "IFCSYSTEM", "IFCDISTRIBUTIONCIRCUIT"):
                groups[args[6]].update(re.findall(r"#\d+", args[4]))

    tags = [order] if isinstance(order, str) else order
    targets = []
    for valve_tag in tags:
        valve = valves[valve_tag]
        pumps = {
            ref
            for members in groups.values() if valve in members
            for ref in members if entities[ref][0] == "IFCPUMP"
        }
        (pump,) = pumps
        args = entities[pump][1]
        origin, _ = placement(args[5])
        targets.append((tag(args), origin[0] * scale, origin[1] * scale))
    return targets


def clamp(value, low, high):
    return max(low, min(high, value))


def heading(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def walk(forward, left, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return {"velocity": [c * forward + s * left, -s * forward + c * left,
                         clamp(-2.2 * yaw, -0.45, 0.45)]}


class Inspection:
    def __init__(self, state):
        self.targets = resolve_work_order(state["order"])
        self.terrain = state["terrain"]
        self.stairs_end = self.terrain[-1][0] + 0.47 if self.terrain else 0.0
        self.phase = "stairs"
        self.index = 0
        self.readings = []
        self.still_since = None
        self.reading = None
        self.last_log = -1
        self.report = {"tag": self.targets[0][0], "readings": self.readings}
        print(f"Order {state['order']!r}: {self.targets}", file=sys.stderr)

    def control(self, state):
        t = state["t"]
        q = state["q"]
        x, y, z = q[:3]
        vx, vy, vz, _, _, wz = state["v"][:6]
        yaw = heading(q)
        tag, px, py = self.targets[self.index]
        park_x = min(px - 0.07, HOUSING_START - 0.43)
        park_y = clamp(py, -1.27, 1.27)
        error = math.hypot(x - px, y - py)
        speed = math.hypot(vx, vy)
        if int(t) != self.last_log and (t < 24 or int(t) % 5 == 0):
            self.last_log = int(t)
            print(f"{t:5.2f} {self.phase:7} xyz=({x:.3f},{y:.3f},{z:.3f}) "
                  f"yaw={yaw:.3f} speed={speed:.3f} sensor={state.get('temperature')!r}",
                  file=sys.stderr)

        if self.phase == "stairs":
            if x < self.stairs_end:
                return walk(0.63, clamp(-1.8 * y, -0.16, 0.16), yaw)
            self.phase = "lane"

        if self.phase == "return":
            if x > DIVIDER_START - 0.55:
                return walk(-0.38, clamp(1.7 * (self.return_y - y), -0.20, 0.20), yaw)
            self.phase = "lane"

        if self.phase == "lane":
            if abs(y - park_y) > 0.11 or x < DIVIDER_START - 0.55:
                vx_goal = clamp(1.40 * (DIVIDER_START - 0.59 - x), -0.22, 0.54)
                vy_goal = clamp(1.65 * (park_y - y), -0.32, 0.32)
                if abs(y - park_y) < 0.11:
                    vx_goal = max(vx_goal, 0.18)
                return walk(vx_goal, vy_goal, yaw)
            self.phase = "approach"

        if self.phase == "approach":
            dx = park_x - x
            if math.hypot(dx, y - park_y) > PARK_TOLERANCE:
                vx_goal = clamp(1.45 * dx - 0.20 * vx, -0.35, 0.55)
                vy_goal = clamp(1.65 * (park_y - y) - 0.16 * vy, -0.26, 0.26)
                # Small velocity requests can leave the walking service standing.
                if abs(dx) > PARK_TOLERANCE:
                    vx_goal = math.copysign(max(0.19, abs(vx_goal)), dx)
                return walk(vx_goal, vy_goal, yaw)
            self.phase = "measure"

        if error > SENSOR_RADIUS - 0.05:
            self.phase = "approach"
            self.still_since = None
            self.reading = None
            return ZERO

        temperature = state.get("temperature")
        if isinstance(temperature, (float, int)) and not isinstance(temperature, bool):
            if self.reading is None:
                print(f"{t:.2f} {tag} {temperature} deg C, range {error:.3f} m",
                      file=sys.stderr)
            self.reading = temperature

        if speed < 0.06 and abs(vz) < 0.08 and abs(wz) < 0.15:
            if self.still_since is None:
                self.still_since = t
        else:
            self.still_since = None
        if self.reading is not None and self.still_since is not None and t - self.still_since >= 1.10:
            self.readings.append(self.reading)
            if self.index + 1 == len(self.targets):
                print(f"{t:.2f} stopped at ({x:.3f},{y:.3f}), report {self.report}",
                      file=sys.stderr)
                return {"done": self.report}
            self.index += 1
            self.phase = "return"
            self.return_y = park_y
            self.still_since = None
            self.reading = None
        return ZERO


def main():
    inspection = None
    for line in sys.stdin:
        state = json.loads(line)
        if inspection is None:
            inspection = Inspection(state)
        command = inspection.control(state)
        print(json.dumps(command, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
