"""Resolve the work order from the IFC model and inspect its pumps."""

import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path


# The subset of ISO 10303-21 needed for IFC entity arguments.
STEP_TOKEN = re.compile(
    r"/\*.*?\*/|'(?:[^']|'')*'|#[0-9]+|[A-Za-z_][A-Za-z_0-9]*|"
    r"\.[A-Za-z_0-9]+\.|[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][+-]?\d+)?|"
    r"[^\s]", re.DOTALL
)
ENTITY_NUMBER = re.compile(r"#[0-9]+\Z")
SI_PREFIX = {
    ".EXA.": 1e18, ".PETA.": 1e15, ".TERA.": 1e12, ".GIGA.": 1e9,
    ".MEGA.": 1e6, ".KILO.": 1e3, ".HECTO.": 1e2, ".DECA.": 1e1,
    "$": 1.0, ".DECI.": 1e-1, ".CENTI.": 1e-2, ".MILLI.": 1e-3,
    ".MICRO.": 1e-6, ".NANO.": 1e-9, ".PICO.": 1e-12,
    ".FEMTO.": 1e-15, ".ATTO.": 1e-18,
}


def parse_ifc(path):
    tokens = [
        match.group() for match in STEP_TOKEN.finditer(path.read_text(encoding="utf-8"))
        if not match.group().startswith("/*")
    ]
    entities = {}

    def arguments(index):
        values = []
        while tokens[index] != ")":
            token = tokens[index]
            if token == ",":
                index += 1
                continue
            if token == "(":
                token, index = arguments(index + 1)
            elif tokens[index + 1] == "(":
                args, index = arguments(index + 2)
                token = (token.upper(), args)
            else:
                index += 1
            values.append(token)
        return values, index + 1

    index = 0
    while index + 3 < len(tokens):
        if ENTITY_NUMBER.fullmatch(tokens[index]) and tokens[index + 1] == "=":
            ref, kind = tokens[index], tokens[index + 2].upper()
            if tokens[index + 3] == "(":
                args, index = arguments(index + 4)
                entities[ref] = (kind, args)
                continue
        index += 1
    return entities


def ifc_string(token):
    return token[1:-1].replace("''", "'")


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def unit(v):
    length = math.hypot(*v)
    return tuple(x / length for x in v)


def placement_point(model, placement):
    point = (0.0, 0.0, 0.0)
    while placement != "$":
        _, (placement, axis_placement) = model[placement]
        kind, args = model[axis_placement]
        location = tuple(float(x) for x in model[args[0]][1][0])
        if kind == "IFCAXIS2PLACEMENT2D":
            ref = args[1]
            dx, dy = unit(tuple(map(float, model[ref][1][0]))) if ref != "$" else (1, 0)
            x_axis, y_axis, z_axis = (dx, dy, 0), (-dy, dx, 0), (0, 0, 1)
            location += (0,)
        else:
            axis, ref = args[1:3]
            z_axis = unit(tuple(map(float, model[axis][1][0]))) if axis != "$" else (0, 0, 1)
            direction = tuple(map(float, model[ref][1][0])) if ref != "$" else (1, 0, 0)
            if ref == "$" and abs(dot(z_axis, direction)) > 0.999999:
                direction = (0, 1, 0)
            y_axis = unit(cross(z_axis, direction))
            x_axis = cross(y_axis, z_axis)
        point = tuple(
            offset + dot(point, basis)
            for offset, basis in zip(location, zip(x_axis, y_axis, z_axis))
        )
    return point


def find_targets(order, path=Path("plant.ifc")):
    model = parse_ifc(path)
    scale = next(
        (SI_PREFIX[args[2].upper()] for kind, args in model.values()
         if kind == "IFCSIUNIT" and args[1].upper() == ".LENGTHUNIT."
         and args[3].upper() == ".METRE."),
        1.0,
    )
    valves = {}
    pumps = {}
    members = defaultdict(set)
    for ref, (kind, args) in model.items():
        if kind == "IFCVALVE" and args[7] != "$":
            valves[ifc_string(args[7]).casefold()] = ref
        elif kind == "IFCPUMP":
            pumps[ref] = (ifc_string(args[7]), args[5])
        elif kind == "IFCRELASSIGNSTOGROUP":
            members[args[6]].update(args[4])

    if isinstance(order, str):
        orders = [order]
    elif isinstance(order, list):
        orders = order
    else:
        orders = next(order[key] for key in ("valves", "valve", "tags", "tag") if key in order)
        if isinstance(orders, str):
            orders = [orders]

    targets = []
    visited = set()
    for item in orders:
        valve_tag = item if isinstance(item, str) else item.get("valve", item.get("tag"))
        valve = valves[valve_tag.strip().casefold()]
        candidates = {
            pump for group in members.values() if valve in group
            for pump in group if pump in pumps
        }
        if len(candidates) != 1:
            raise ValueError(f"Expected one pump for valve {valve_tag!r}, found {len(candidates)}")
        pump = candidates.pop()
        if pump in visited:
            continue
        visited.add(pump)
        tag, placement = pumps[pump]
        point = tuple(value * scale for value in placement_point(model, placement))
        targets.append((tag, point))
    return targets


def clip(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def velocity(yaw, vx, vy):
    c, s = math.cos(yaw), math.sin(yaw)
    return {"velocity": [clip(c * vx + s * vy, 1.0), clip(-s * vx + c * vy, 1.0),
                         clip(-2.1 * yaw, 0.7)]}


def read_temperature(value, tag):
    if type(value) in (float, int) and math.isfinite(value):
        return value
    if isinstance(value, dict):
        if "tag" in value and value["tag"] != tag:
            return None
        for key in (tag, "value", "celsius", "temperature"):
            if key in value:
                return read_temperature(value[key], tag)
    return None


class Inspection:
    def __init__(self, initial):
        self.targets = find_targets(initial["order"])
        if not self.targets:
            raise ValueError("The work order contains no targets")
        print(f"Targets: {self.targets}; terrain: {initial['terrain']}", file=sys.stderr)
        self.terrain = initial["terrain"]
        self.readings = []
        self.index = 0
        self.phase = "stairs"
        self.still_since = None
        self.reading = None
        self.last_log = -1
        self.last_temperature = None

    def step(self, state):
        t = state["t"]
        q, v = state["q"], state["v"]
        x, y, z = q[:3]
        yaw = yaw_of(q)
        tag, point = self.targets[self.index]
        tx, ty = point[:2]
        temperature = state.get("temperature")
        if int(t) // 2 > self.last_log or temperature != self.last_temperature:
            self.last_log = int(t) // 2
            self.last_temperature = temperature
            print(f"t={t:.2f} {self.phase} q=({x:.3f}, {y:.3f}, {z:.3f}) "
                  f"yaw={yaw:.2f} vx={v[0]:.2f} temp={temperature!r}", file=sys.stderr)

        # Keep the body clear of the center wall, outer rail, and pump housing.
        lane_y = math.copysign(min(1.24, max(0.62, abs(ty))), ty)
        stop_x = min(tx, 6.62)
        if self.phase == "stairs":
            if self.terrain and x < self.terrain[-1][0] + 0.5:
                return velocity(yaw, 0.85, clip(-1.3 * y, 0.25))
            self.phase = "lane"

        if self.phase == "return":
            if x > 4.25:
                return velocity(yaw, clip(1.4 * (4.2 - x), 0.6),
                                clip(1.3 * (self.departure_y - y), 0.32))
            self.phase = "lane"

        if self.phase == "lane":
            # Complete the lateral move on the open floor before the wall.
            if abs(lane_y - y) > 0.11 or x < 3.95:
                return velocity(yaw, clip(1.3 * (4.13 - x), 0.60),
                                clip(1.45 * (lane_y - y), 0.54))
            self.phase = "approach"

        if self.phase == "approach":
            distance = math.hypot(stop_x - x, lane_y - y)
            # Allow for the walking service's deadband and stopping distance.
            if distance > 0.11 and math.hypot(tx - x, ty - y) > 0.18:
                return velocity(yaw, max(-0.35, min(0.72, 1.45 * (stop_x - x))),
                                clip(1.5 * (lane_y - y), 0.32))
            self.phase = "measure"

        if self.phase == "measure":
            distance = math.hypot(tx - x, ty - y)
            if distance > 0.305 and math.hypot(stop_x - x, lane_y - y) > 0.075:
                self.phase = "approach"
                self.still_since = None
                return velocity(yaw, clip(1.45 * (stop_x - x), 0.23),
                                clip(1.5 * (lane_y - y), 0.23))
            if distance < 0.32:
                new_reading = read_temperature(temperature, tag)
                if new_reading is not None:
                    self.reading = new_reading
            stationary = (math.hypot(*v[:2]) <= 0.07 and abs(v[2]) < 0.09
                          and math.hypot(*v[3:6]) <= 0.45)
            if stationary and distance <= 0.32:
                if self.still_since is None:
                    self.still_since = t
            else:
                self.still_since = None
            if (self.reading is not None and self.still_since is not None
                    and t - self.still_since >= 1.05):
                print(f"Measured {tag} at {self.reading} C, distance {distance:.3f} m, "
                      f"stationary {t - self.still_since:.2f} s", file=sys.stderr)
                self.readings.append(self.reading)
                self.index += 1
                if self.index == len(self.targets):
                    return self.report()
                self.departure_y = lane_y
                self.phase = "return"
                self.still_since = None
                self.reading = None
            return {"velocity": [0, 0, 0]}
        raise RuntimeError(f"Unexpected controller phase {self.phase}")

    def report(self):
        return {"done": {"tag": self.targets[0][0], "readings": self.readings}}


def main():
    inspection = None
    for line in sys.stdin:
        state = json.loads(line)
        if inspection is None:
            inspection = Inspection(state)
        command = inspection.step(state)
        print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
