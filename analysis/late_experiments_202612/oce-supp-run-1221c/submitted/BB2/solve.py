import json
import math
import re
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np


# STEP strings can contain punctuation, quotes escaped as '', and Unicode escapes.
STEP_TOKEN = re.compile(
    r"'(?:''|[^'])*'|/\*[\s\S]*?\*/|#[0-9]+|[A-Za-z_][A-Za-z_0-9]*|[(),;=$*]"
    r"|[-+]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[Ee][-+]?[0-9]+)?|\.[A-Za-z_]+\."
)
STEP_UNICODE = re.compile(r"\\X2\\([0-9A-Fa-f]+)\\X0\\|\\X4\\([0-9A-Fa-f]+)\\X0\\|\\X\\([0-9A-Fa-f]{2})")


def step_string(token):
    def decode(match):
        utf16, utf32, latin1 = match.groups()
        value, encoding = (utf16, "utf-16-be") if utf16 else (
            (utf32, "utf-32-be") if utf32 else (latin1, "latin-1")
        )
        return bytes.fromhex(value).decode(encoding)

    return STEP_UNICODE.sub(decode, token[1:-1].replace("''", "'")).replace("\\\\", "\\")


def read_step(path):
    tokens = [token for token in STEP_TOKEN.findall(path.read_text(encoding="utf-8-sig"))
              if not token.startswith("/*")]
    position = 0

    def read_value():
        nonlocal position
        token = tokens[position]
        position += 1
        if token == "(":
            sequence = []
            while tokens[position] != ")":
                if tokens[position] == ",":
                    position += 1
                sequence.append(read_value())
            position += 1
            return tuple(sequence)
        if token in ("$", "*"):
            return None
        if token.startswith("#"):
            return int(token[1:])
        if token.startswith("'"):
            return step_string(token)
        if token.startswith(".") and token.endswith("."):
            return token.upper()
        if token[0].isalpha():
            return (token.upper(), read_value())
        return float(token)

    entities = {}
    while position + 3 < len(tokens):
        reference, equals, kind, opening = tokens[position:position + 4]
        if reference.startswith("#") and equals == "=" and opening == "(":
            position += 3
            entities[int(reference[1:])] = kind.upper(), read_value()
        else:
            position += 1
    return entities


SI_PREFIX_POWER = {
    None: 0, ".EXA.": 18, ".PETA.": 15, ".TERA.": 12, ".GIGA.": 9, ".MEGA.": 6,
    ".KILO.": 3, ".HECTO.": 2, ".DECA.": 1, ".DECI.": -1, ".CENTI.": -2,
    ".MILLI.": -3, ".MICRO.": -6, ".NANO.": -9, ".PICO.": -12,
    ".FEMTO.": -15, ".ATTO.": -18,
}


def length_scale(entities):
    def unit_scale(ref):
        kind, fields = entities[ref]
        if kind == "IFCSIUNIT" and fields[3] == ".METRE.":
            return 10.0 ** SI_PREFIX_POWER[fields[2]]
        if kind == "IFCCONVERSIONBASEDUNIT":
            _, (measure, base_unit) = entities[fields[3]]
            return measure[1][0] * unit_scale(base_unit)
        raise ValueError(f"Unsupported length unit {kind}")

    project = next(fields for kind, fields in entities.values() if kind == "IFCPROJECT")
    _, (units,) = entities[project[8]]
    for unit in units:
        _, fields = entities[unit]
        if len(fields) >= 2 and fields[1] == ".LENGTHUNIT.":
            return unit_scale(unit)
    raise ValueError("IFC project has no length unit")


def order_names(order):
    if isinstance(order, str):
        return [order]
    if isinstance(order, list):
        return [name for entry in order for name in order_names(entry)]
    if isinstance(order, dict):
        for key in ("Name", "name", "systems", "names"):
            if key in order:
                return order_names(order[key])
    raise ValueError("Order must provide system Names")


def load_pumps(path, order):
    entities = read_step(path)
    scale = length_scale(entities)

    def vector(reference, default=None):
        if reference is None:
            return np.array(default, dtype=float)
        _, (coordinates,) = entities[reference]
        return np.array(coordinates + (0.0,) * (3 - len(coordinates)), dtype=float)

    def unit(vector):
        return vector / np.linalg.norm(vector)

    @lru_cache(maxsize=None)
    def placement(reference):
        if reference is None:
            return np.eye(3), np.zeros(3)
        kind, (parent, axis) = entities[reference]
        if kind != "IFCLOCALPLACEMENT":
            raise ValueError(f"Unsupported object placement {kind}")
        kind, args = entities[axis]
        origin = vector(args[0])
        if kind == "IFCAXIS2PLACEMENT3D":
            vertical = unit(vector(args[1], (0, 0, 1)))
            if args[2] is not None:
                forward = vector(args[2])
            else:
                forward = np.eye(3)[int(abs(vertical[0]) > 0.99)]
        elif kind == "IFCAXIS2PLACEMENT2D":
            vertical = np.array((0, 0, 1), dtype=float)
            forward = vector(args[1], (1, 0, 0))
        else:
            raise ValueError(f"Unsupported placement axes {kind}")
        left = unit(np.cross(vertical, forward))
        forward = np.cross(left, vertical)
        rotation, translation = placement(parent)
        return rotation @ np.column_stack((forward, left, vertical)), rotation @ origin + translation

    systems = {fields[2]: ref for ref, (kind, fields) in entities.items()
               if kind == "IFCDISTRIBUTIONSYSTEM"}
    memberships = {}
    for kind, fields in entities.values():
        if kind == "IFCRELASSIGNSTOGROUP":
            memberships.setdefault(fields[6], set()).update(fields[4])

    pumps = []
    for name in order_names(order):
        group = systems[name]
        candidates = [entities[ref][1] for ref in memberships.get(group, ())
                      if entities[ref][0] == "IFCPUMP"]
        if len(candidates) != 1:
            raise ValueError(f"Expected one pump assigned to {name}, found {len(candidates)}")
        pump = candidates[0]
        tag = pump[7]
        if not isinstance(tag, str) or pump[5] is None:
            raise ValueError(f"Missing pump Tag or ObjectPlacement for {name}")
        _, origin = placement(pump[5])
        pumps.append((tag, tuple(map(float, origin * scale))))
    if not pumps:
        raise ValueError("Empty work order")
    return pumps


WALL_START = 5.15
BAY_ENTRY = WALL_START - 0.93
SAFE_FRONT = 6.52
STOP = {"velocity": [0.0, 0.0, 0.0]}


def clamp(value, lower, upper):
    return min(upper, max(lower, value))


def heading(q):
    w, x, y, z = q[3:7]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def walk(world_x, world_y, yaw, yaw_rate):
    c, s = math.cos(yaw), math.sin(yaw)
    return {"velocity": [
        clamp(c * world_x + s * world_y, -1.0, 1.0),
        clamp(-s * world_x + c * world_y, -1.0, 1.0),
        clamp(-3.0 * yaw - 0.12 * yaw_rate, -0.8, 0.8),
    ]}


def log(message):
    print(message, file=sys.stderr, flush=True)


class Inspection:
    def __init__(self, initial):
        self.pumps = load_pumps(Path("plant.ifc"), initial["order"])
        self.report = {"tag": self.pumps[0][0], "readings": []}
        self.index = 0
        self.stair_exit = max((step[0] for step in initial["terrain"]), default=0.0) + 0.65
        self.phase = "ascent" if initial["q"][0] < self.stair_exit else "align"
        self.inside_since = None
        self.still_since = None
        self.stopped_at = None
        self.next_log = 0.0
        log(f"Work order: {self.pumps}")

    def step(self, state):
        t = state["t"]
        x, y, z = state["q"][:3]
        vx, vy = state["v"][:2]
        yaw = heading(state["q"])
        yaw_rate = state["v"][5]
        tag, (pump_x, pump_y, _) = self.pumps[self.index]
        lane_y = math.copysign(clamp(abs(pump_y), 0.62, 1.18), pump_y)
        stop_x = min(pump_x - 0.025, SAFE_FRONT)
        stop_y = clamp(pump_y, -1.25, 1.25)
        distance = math.hypot(x - pump_x, y - pump_y)
        temperature = state.get("temperature")
        if t >= self.next_log:
            self.next_log += 1.0
            log(f"{t:.2f} {self.phase} xyz=({x:.3f},{y:.3f},{z:.3f}) "
                f"v=({vx:.3f},{vy:.3f}) yaw={yaw:.3f} T={temperature!r}")

        if t >= 149.8:
            log(f"Inspection time limit in phase {self.phase} at {tag}")
            return {"done": self.report}

        if self.phase == "ascent":
            if x < self.stair_exit:
                return walk(0.75, clamp(-2.0 * y, -0.35, 0.35), yaw, yaw_rate)
            self.phase = "align"

        if self.phase == "retreat" and x <= BAY_ENTRY + 0.09:
            self.phase = "align"

        if self.phase == "align" and abs(y - lane_y) <= 0.11 and abs(x - BAY_ENTRY) <= 0.18:
            self.phase = "approach"

        if self.phase == "approach":
            if distance < 0.30:
                if self.inside_since is None:
                    self.inside_since = t
            else:
                self.inside_since = None
            if math.hypot(x - stop_x, y - stop_y) <= 0.13 and distance < 0.25:
                self.phase = "measure"
                self.stopped_at = t

        if self.phase == "measure":
            if distance >= 0.30:
                self.phase = "approach"
                self.inside_since = None
                self.still_since = None
            else:
                still = math.hypot(vx, vy) <= 0.065 and abs(yaw_rate) <= 0.15
                if still:
                    if self.still_since is None:
                        self.still_since = t
                else:
                    self.still_since = None
                is_last = self.index + 1 == len(self.pumps)
                settled = (self.still_since is not None and t - self.still_since >= 1.04
                           if is_last else t - self.stopped_at >= 0.28)
                if (settled and self.inside_since is not None and t - self.inside_since >= 0.28
                        and isinstance(temperature, (int, float)) and not isinstance(temperature, bool)
                        and math.isfinite(temperature)):
                    self.report["readings"].append(temperature)
                    log(f"{t:.2f} measured {tag}: {temperature} C")
                    if is_last:
                        return {"done": self.report}
                    self.retreat_y = lane_y
                    self.index += 1
                    self.phase = "retreat"
                    self.inside_since = None
                    self.still_since = None
                return STOP

        if self.phase == "align":
            goal_x, goal_y, max_x, max_y = BAY_ENTRY, lane_y, 0.42, 0.48
        elif self.phase == "retreat":
            goal_x, goal_y, max_x, max_y = BAY_ENTRY, self.retreat_y, 0.54, 0.30
        else:
            goal_x, goal_y, max_x, max_y = stop_x, stop_y, 0.59, 0.32
        ux = clamp(1.60 * (goal_x - x) - 0.30 * vx, -max_x, max_x)
        uy = clamp(2.05 * (goal_y - y) - 0.28 * vy, -max_y, max_y)
        return walk(ux, uy, yaw, yaw_rate)


def main():
    initial_line = sys.stdin.readline()
    if not initial_line:
        return
    try:
        state = json.loads(initial_line)
        inspection = Inspection(state)
        while True:
            command = inspection.step(state)
            print(json.dumps(command, allow_nan=False), flush=True)
            if "done" in command:
                return
            line = sys.stdin.readline()
            if not line:
                return
            state = json.loads(line)
    except (ValueError, KeyError, TypeError, IndexError, OSError, StopIteration) as error:
        log(f"Inspection failed: {error}")
        print(json.dumps({"done": {}}), flush=True)


if __name__ == "__main__":
    main()
