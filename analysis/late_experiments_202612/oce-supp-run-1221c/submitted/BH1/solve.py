"""Read an IFC work order and take temperature readings through the Go2 interface."""

from functools import lru_cache
import json
import math
from pathlib import Path
import re
import sys

import numpy as np


TOKEN = re.compile(
    r"/\*.*?\*/|'(?:[^']|'')*'|#\d+|"
    r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][+-]?\d+)?|"
    r"\.[A-Za-z_][A-Za-z_0-9]*\.|[A-Za-z_][A-Za-z_0-9-]*|[^\s]",
    re.DOTALL,
)
SI_PREFIX = dict(zip(
    ("EXA", "PETA", "TERA", "GIGA", "MEGA", "KILO", "HECTO", "DECA", "",
     "DECI", "CENTI", "MILLI", "MICRO", "NANO", "PICO", "FEMTO", "ATTO"),
    (1e18, 1e15, 1e12, 1e9, 1e6, 1e3, 1e2, 1e1, 1.0,
     1e-1, 1e-2, 1e-3, 1e-6, 1e-9, 1e-12, 1e-15, 1e-18),
))
SYSTEM_TYPES = {"IFCDISTRIBUTIONSYSTEM", "IFCDISTRIBUTIONCIRCUIT", "IFCSYSTEM"}
ZERO_VELOCITY = {"velocity": [0.0, 0.0, 0.0]}
STAGING_X = 4.60
MAX_APPROACH_X = 6.56
MIN_LANE_Y = 0.53
MAX_LANE_Y = 1.32


def log(*args):
    print(*args, file=sys.stderr, flush=True)


def decode_string(token):
    value = token[1:-1].replace("''", "'")
    return re.sub(
        r"\\X([24])\\([\dA-Fa-f]+)\\X0\\|\\X\\([\dA-Fa-f]{2})",
        lambda m: (bytes.fromhex(m[2]).decode("utf-16-be" if m[1] == "2" else "utf-32-be")
                   if m[1] else chr(int(m[3], 16))),
        value,
    )


def parse_entities(source):
    """Read STEP values needed by IFC attributes, including aggregates and references."""
    tokens = [m[0] for m in TOKEN.finditer(source) if not m[0].startswith("/*")]
    pos = 0

    def read_value():
        nonlocal pos
        token = tokens[pos]
        pos += 1
        if token == "(":
            values = []
            while tokens[pos] != ")":
                if values:
                    if tokens[pos] != ",":
                        raise ValueError("Expected comma in STEP aggregate")
                    pos += 1
                values.append(read_value())
            pos += 1
            return tuple(values)
        if token in ("$", "*"):
            return None
        if token.startswith("'"):
            return decode_string(token)
        if token.startswith("#"):
            return token
        if token.startswith(".") and token.endswith("."):
            return token[1:-1].upper()
        if token[0] in "+-.0123456789":
            return float(token)
        if tokens[pos] == "(":
            return token.upper(), read_value()
        raise ValueError(f"Unexpected STEP token {token!r}")

    entities = {}
    while pos + 2 < len(tokens):
        if tokens[pos].startswith("#") and tokens[pos + 1] == "=":
            key = tokens[pos]
            pos += 2
            entities[key] = read_value()
        else:
            pos += 1
    return entities


def unit_scale(entities, ref):
    kind, args = entities[ref]
    if kind == "IFCSIUNIT" and args[3] == "METRE":
        return SI_PREFIX[args[2] or ""]
    if kind == "IFCCONVERSIONBASEDUNIT":
        _, (value, base_unit) = entities[args[3]]
        if isinstance(value, tuple):
            value = value[1][0]
        return value * unit_scale(entities, base_unit)
    raise ValueError(f"Unsupported IFC length unit {kind}")


def xyz(values):
    return np.array((*values, 0.0) if len(values) == 2 else values, dtype=float)


def normalized(vector):
    return vector / np.linalg.norm(vector)


def resolve_pumps(path, names):
    entities = parse_entities(path.read_text(encoding="utf-8-sig"))
    project, = (args for kind, args in entities.values() if kind == "IFCPROJECT")
    _, (unit_refs,) = entities[project[8]]
    length_ref, = (
        ref for ref in unit_refs
        if len(entities[ref][1]) > 1 and entities[ref][1][1] == "LENGTHUNIT"
    )
    meters = unit_scale(entities, length_ref)

    @lru_cache(maxsize=None)
    def placement(ref):
        if ref is None:
            return np.eye(4)
        kind, (parent, relative) = entities[ref]
        if kind != "IFCLOCALPLACEMENT":
            raise ValueError(f"Unsupported placement {kind}")
        axes, args = entities[relative]
        local = np.eye(4)
        local[:3, 3] = xyz(entities[args[0]][1][0]) * meters
        if axes == "IFCAXIS2PLACEMENT3D":
            z_axis = normalized(xyz(entities[args[1]][1][0])) if args[1] else np.array([0., 0., 1.])
            hint = xyz(entities[args[2]][1][0]) if args[2] else np.array([1., 0., 0.])
            if not args[2] and abs(z_axis[0]) > 0.999:
                hint = np.array([0., 1., 0.])
            x_axis = normalized(hint - np.dot(hint, z_axis) * z_axis)
            local[:3, :3] = np.column_stack((x_axis, np.cross(z_axis, x_axis), z_axis))
        elif axes == "IFCAXIS2PLACEMENT2D":
            x_axis = normalized(xyz(entities[args[1]][1][0])) if args[1] else np.array([1., 0., 0.])
            local[:3, 0] = x_axis
            local[:3, 1] = (-x_axis[1], x_axis[0], 0.)
        else:
            raise ValueError(f"Unsupported placement axes {axes}")
        return placement(parent) @ local

    systems = {}
    for ref, (kind, args) in entities.items():
        if kind in SYSTEM_TYPES and args[2] in names:
            if args[2] in systems:
                raise ValueError(f"Duplicate IFC system name {args[2]!r}")
            systems[args[2]] = ref
    memberships = {}
    for kind, args in entities.values():
        if kind in {"IFCRELASSIGNSTOGROUP", "IFCRELASSIGNSTOGROUPBYFACTOR"}:
            memberships.setdefault(args[6], set()).update(args[4])

    pumps = []
    for name in names:
        if name not in systems:
            raise ValueError(f"IFC system {name!r} was not found")
        pump_refs = [ref for ref in memberships.get(systems[name], ()) if entities[ref][0] == "IFCPUMP"]
        if len(pump_refs) != 1:
            raise ValueError(f"System {name!r} has {len(pump_refs)} pumps")
        _, args = entities[pump_refs[0]]
        if not isinstance(args[7], str) or args[5] is None:
            raise ValueError(f"Pump in {name!r} is missing a tag or placement")
        point = tuple(map(float, placement(args[5])[:2, 3]))
        if not all(map(math.isfinite, point)):
            raise ValueError(f"Invalid pump placement for {name!r}")
        pumps.append((args[7], point))
    return pumps


def order_names(order):
    if isinstance(order, str) and order:
        return [order]
    if isinstance(order, list) and order:
        return [name for entry in order for name in order_names(entry)]
    if isinstance(order, dict):
        for field in ("Name", "name", "names", "systems"):
            if field in order:
                return order_names(order[field])
    raise ValueError(f"Unsupported work order {order!r}")


def clip(value, limit):
    return max(-limit, min(limit, value))


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def yaw_of(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def travel(state, goal, max_speed, stair=False):
    x, y = state["q"][:2]
    yaw = yaw_of(state["q"])
    cosine, sine = math.cos(yaw), math.sin(yaw)
    if stair:
        vx = max(0.35, min(max_speed, 1.7 * (goal[0] - x)))
        vy = clip(0.8 * (goal[1] - y), 0.16)
        turn = clip(-0.65 * yaw, 0.2)
    else:
        error = distance((x, y), goal)
        if error < 0.01:
            return ZERO_VELOCITY
        speed = min(max_speed, max(0.16, 1.5 * error))
        vx, vy = speed * (goal[0] - x) / error, speed * (goal[1] - y) / error
        turn = clip(-1.3 * yaw, 0.4)
    return {"velocity": [cosine * vx + sine * vy, -sine * vx + cosine * vy, turn]}


class Inspection:
    def __init__(self, first_state):
        self.pumps = resolve_pumps(Path("plant.ifc"), order_names(first_state["order"]))
        self.readings = []
        self.climb_end = max(3.80, max((step[0] for step in first_state["terrain"]), default=0) + 0.85)
        self.climbing = first_state["q"][0] < self.climb_end
        self.route = []
        self.still_since = None
        self.waiting_since = None
        self.temperature = None
        self.next_log = 0.0
        log("Requested pumps:", self.pumps)

    def plan_route(self, position, point):
        lane_y = math.copysign(max(MIN_LANE_Y, min(MAX_LANE_Y, abs(point[1]))), point[1])
        sample = (min(MAX_APPROACH_X, point[0] - 0.07), lane_y)
        sample_offset = distance(sample, point)
        if sample_offset >= 0.28:
            raise ValueError(f"No safe measurement position for pump at {point}")
        if position[0] > STAGING_X + 0.13 and (position[1] * lane_y < 0 or abs(position[1]) < MIN_LANE_Y):
            self.route.append(((STAGING_X, position[1]), 0.55, 0.12))
        if position[0] < STAGING_X or self.route:
            self.route.append(((STAGING_X, lane_y), 0.53, 0.09))
        # Stop inside the sensing area with room for braking and stance adjustment.
        self.route.append((sample, 0.48, min(0.11, 0.28 - sample_offset)))
        self.still_since = None
        self.waiting_since = None
        self.temperature = None
        log("Route:", self.route)

    def stop(self):
        return {"done": {"tag": self.pumps[0][0], "readings": self.readings}}

    def update(self, state):
        t = state["t"]
        position = state["q"][:2]
        if t >= self.next_log:
            self.next_log = t + 2
            log("State", round(t, 2), [round(value, 3) for value in state["q"][:3]],
                "temperature", state.get("temperature"))
        if t >= 149.8:
            log("Inspection timed out with", len(self.readings), "readings")
            return self.stop()
        if self.climbing:
            if position[0] < self.climb_end:
                return travel(state, (self.climb_end, 0.), 0.65, stair=True)
            self.climbing = False

        tag, point = self.pumps[len(self.readings)]
        if not self.route and self.waiting_since is None:
            self.plan_route(position, point)
        while self.route:
            goal, speed, tolerance = self.route[0]
            if distance(position, goal) > tolerance:
                return travel(state, goal, speed)
            self.route.pop(0)

        if self.waiting_since is None:
            self.waiting_since = t
            log("Stopping for", tag, "at", position)
        if distance(position, point) > 0.31:
            self.plan_route(position, point)
            return ZERO_VELOCITY

        sensor = state.get("temperature")
        if type(sensor) in (int, float) and math.isfinite(sensor):
            self.temperature = sensor
        if math.hypot(*state["v"][:2]) <= 0.09 and abs(state["v"][5]) <= 0.25:
            if self.still_since is None:
                self.still_since = t
        else:
            self.still_since = None
        stable_time = 1.04 if len(self.readings) + 1 == len(self.pumps) else 0.30
        if self.temperature is not None and self.still_since is not None and t - self.still_since >= stable_time:
            self.readings.append(self.temperature)
            log("Measured", tag, self.temperature, "at", round(t, 2),
                "after", round(t - self.still_since, 2), "seconds still")
            if len(self.readings) == len(self.pumps):
                return self.stop()
            self.waiting_since = None
        return ZERO_VELOCITY


def main():
    inspection = None
    for line in sys.stdin:
        try:
            state = json.loads(line)
            if inspection is None:
                inspection = Inspection(state)
            command = inspection.update(state)
        except (ValueError, KeyError, IndexError, TypeError, OSError) as error:
            log("Inspection stopped:", error)
            command = inspection.stop() if inspection is not None else {"done": {"tag": "", "readings": []}}
        print(json.dumps(command, allow_nan=False, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
