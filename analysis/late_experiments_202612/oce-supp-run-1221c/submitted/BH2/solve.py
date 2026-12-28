import json
import math
import re
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np


STEP_TOKEN = re.compile(
    r"/\*[\s\S]*?\*/|'(?:[^']|'')*'|\"[0-9A-Fa-f]*\"|#[0-9]+"
    r"|\.[A-Za-z_][A-Za-z_0-9]*\."
    r"|[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[Ee][+-]?[0-9]+)?"
    r"|[A-Za-z_][A-Za-z_0-9-]*|[(),;=$*]"
)
STEP_ESCAPE = re.compile(
    r"\\X([24])\\([0-9A-Fa-f]+)\\X0\\|\\X\\([0-9A-Fa-f]{2})"
    r"|\\S\\(.)|\\\\"
)
SI_PREFIXES = {
    "$": 0, ".EXA.": 18, ".PETA.": 15, ".TERA.": 12, ".GIGA.": 9,
    ".MEGA.": 6, ".KILO.": 3, ".HECTO.": 2, ".DECA.": 1,
    ".DECI.": -1, ".CENTI.": -2, ".MILLI.": -3, ".MICRO.": -6,
    ".NANO.": -9, ".PICO.": -12, ".FEMTO.": -15, ".ATTO.": -18,
}
SYSTEM_TYPES = {"IFCDISTRIBUTIONSYSTEM", "IFCDISTRIBUTIONCIRCUIT", "IFCSYSTEM"}
GROUP_RELATIONS = {"IFCRELASSIGNSTOGROUP", "IFCRELASSIGNSTOGROUPBYFACTOR"}


def log(*args):
    print(*args, file=sys.stderr, flush=True)


def step_string(token):
    if not token.startswith("'"):
        raise ValueError(f"Expected an IFC string, received {token!r}")

    def decode(match):
        width, unicode_hex, byte_hex, shifted = match.groups()
        if width:
            codec = "utf-16-be" if width == "2" else "utf-32-be"
            return bytes.fromhex(unicode_hex).decode(codec)
        if byte_hex:
            return chr(int(byte_hex, 16))
        if shifted:
            return chr(ord(shifted) + 128)
        return "\\"

    return STEP_ESCAPE.sub(decode, token[1:-1]).replace("''", "'")


def parse_step(path):
    tokens = [
        match.group() for match in STEP_TOKEN.finditer(path.read_text(encoding="utf-8-sig"))
        if not match.group().startswith("/*")
    ]

    def arguments(index):
        if tokens[index] != "(":
            raise ValueError("Expected an IFC parameter list")
        result = []
        index += 1
        while tokens[index] != ")":
            token = tokens[index]
            if token == "(":
                value, index = arguments(index)
            elif tokens[index + 1] == "(":
                parameters, index = arguments(index + 1)
                value = (token.upper(), parameters)
            else:
                value, index = token, index + 1
            result.append(value)
            if tokens[index] == ")":
                break
            if tokens[index] != ",":
                raise ValueError("Invalid IFC parameter delimiter")
            index += 1
        return result, index + 1

    entities = {}
    index = 0
    while index < len(tokens) - 1:
        token = tokens[index]
        if token.startswith("#") and tokens[index + 1] == "=":
            kind = tokens[index + 2].upper()
            fields, index = arguments(index + 3)
            entities[token] = kind, fields
        else:
            index += 1
    return entities


def order_names(order):
    if isinstance(order, str) and order:
        return [order]
    if isinstance(order, list) and order:
        return [name for entry in order for name in order_names(entry)]
    if isinstance(order, dict) and "Name" in order:
        return order_names(order["Name"])
    raise ValueError("Expected one or more distribution system Names")


def load_targets(order, path=Path("plant.ifc")):
    entities = parse_step(path)
    project = next(fields for kind, fields in entities.values() if kind == "IFCPROJECT")
    unit_refs = entities[project[8]][1][0]

    @lru_cache(maxsize=None)
    def unit_scale(ref):
        kind, fields = entities[ref]
        if kind == "IFCSIUNIT" and fields[3].upper() == ".METRE.":
            return 10.0 ** SI_PREFIXES[fields[2].upper()]
        if kind == "IFCCONVERSIONBASEDUNIT":
            amount, source = entities[fields[3]][1]
            return float(amount[1][0]) * unit_scale(source)
        raise ValueError(f"Unsupported IFC length unit {kind}")

    length_ref = next(ref for ref in unit_refs if entities[ref][1][1].upper() == ".LENGTHUNIT.")
    scale = unit_scale(length_ref)

    def vector(ref, default):
        if ref == "$":
            return np.array(default, dtype=float)
        values = [float(value) for value in entities[ref][1][0]]
        return np.array(values + [0.0] * (3 - len(values)), dtype=float)

    def normal(vector):
        length = np.linalg.norm(vector)
        if length < 1e-12:
            raise ValueError("Degenerate IFC placement axis")
        return vector / length

    def axis_placement(ref):
        kind, fields = entities[ref]
        result = np.eye(4)
        result[:3, 3] = vector(fields[0], (0, 0, 0))
        if kind == "IFCAXIS2PLACEMENT3D":
            z_axis = normal(vector(fields[1] if len(fields) > 1 else "$", (0, 0, 1)))
            default_x = (0, 1, 0) if abs(z_axis[0]) > 0.99 else (1, 0, 0)
            direction = vector(fields[2] if len(fields) > 2 else "$", default_x)
        elif kind == "IFCAXIS2PLACEMENT2D":
            z_axis = np.array([0.0, 0.0, 1.0])
            direction = vector(fields[1] if len(fields) > 1 else "$", (1, 0, 0))
        else:
            raise ValueError(f"Unsupported IFC axis placement {kind}")
        y_axis = normal(np.cross(z_axis, direction))
        x_axis = np.cross(y_axis, z_axis)
        result[:3, :3] = np.column_stack((x_axis, y_axis, z_axis))
        return result

    @lru_cache(maxsize=None)
    def local_placement(ref):
        kind, fields = entities[ref]
        if kind != "IFCLOCALPLACEMENT":
            raise ValueError(f"Unsupported IFC object placement {kind}")
        parent, relative = fields
        matrix = axis_placement(relative)
        return matrix if parent == "$" else local_placement(parent) @ matrix

    targets = []
    for name in order_names(order):
        groups = {
            ref for ref, (kind, fields) in entities.items()
            if kind in SYSTEM_TYPES and fields[2] != "$" and step_string(fields[2]) == name
        }
        pump_refs = {
            ref for kind, fields in entities.values()
            if kind in GROUP_RELATIONS and fields[6] in groups
            for ref in fields[4] if entities[ref][0] == "IFCPUMP"
        }
        if len(groups) != 1 or len(pump_refs) != 1:
            raise ValueError(f"Expected one system and its pump for {name!r}")
        pump = entities[next(iter(pump_refs))][1]
        position = local_placement(pump[5])[:3, 3] * scale
        x, y = map(float, position[:2])
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError(f"Invalid pump position for {name!r}")
        targets.append((step_string(pump[7]), x, y))
    return targets


def clip(value, limit):
    return max(-limit, min(limit, value))


def drive(yaw, forward, left):
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return {"velocity": [
        clip(cosine * forward + sine * left, 1.0),
        clip(-sine * forward + cosine * left, 1.0),
        clip(-2.0 * yaw, 0.75),
    ]}


def distance(x, y, target_x, target_y):
    return math.hypot(x - target_x, y - target_y)


ZERO = {"velocity": [0.0, 0.0, 0.0]}
WALL_GATE = 4.42
CABINET_STOP_X = 6.55
INNER_LANE_Y = 0.54
OUTER_LANE_Y = 1.22


class Inspection:
    def __init__(self, first):
        self.targets = load_targets(first["order"])
        log("Requested pumps", self.targets)
        self.readings = []
        self.index = 0
        self.stair_exit = max(step[0] for step in first["terrain"]) + 0.85 if first["terrain"] else 0.0
        self.phase = "stairs"
        self.stop_started = None
        self.still_since = None
        self.close_since = None
        self.reading = None
        self.next_trace = 0.0
        self.last_progress = first["t"]
        self.best_distance = math.inf

    def set_phase(self, phase, t):
        log(f"{t:.2f} s: {phase}")
        self.phase = phase
        self.best_distance = math.inf
        self.last_progress = t

    def check_progress(self, t, remaining):
        if remaining < self.best_distance - 0.04:
            self.best_distance = remaining
            self.last_progress = t
        return t - self.last_progress < 12.0

    def report(self):
        return {"done": {"tag": self.targets[0][0], "readings": self.readings}}

    def update(self, state):
        t = state["t"]
        x, y, z, w, qx, qy, qz = state["q"][:7]
        vx, vy, vz, wx, wy, wz = state["v"][:6]
        yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        upright = 1 - 2 * (qx * qx + qy * qy)
        if t >= self.next_trace:
            log(f"{t:.2f} s {self.phase} xyz=({x:.3f},{y:.3f},{z:.3f}) "
                f"yaw={yaw:.2f} speed={math.hypot(vx, vy):.2f}")
            self.next_trace = t + 1.0

        tag, target_x, target_y = self.targets[self.index]
        aim_x = min(target_x - 0.07, CABINET_STOP_X)
        lane = math.copysign(1.0, target_y)
        aim_y = lane * max(INNER_LANE_Y, min(OUTER_LANE_Y, abs(target_y)))
        pump_range = distance(x, y, target_x, target_y)
        if upright < 0.65 or z < 0.18 or t >= 149.8:
            log(f"{t:.2f} s: inspection ended early")
            return self.report()

        if self.phase == "stairs":
            if x < self.stair_exit:
                if not self.check_progress(t, self.stair_exit - x):
                    log("No progress on the stairs")
                    return self.report()
                return drive(yaw, 0.55, clip(-1.4 * y, 0.20))
            self.set_phase("align", t)

        if self.phase == "return":
            if x > WALL_GATE + 0.06:
                if not self.check_progress(t, x - WALL_GATE):
                    log("No progress clearing the partition")
                    return self.report()
                return drive(yaw, clip(1.4 * (WALL_GATE - x), 0.42),
                             clip(1.6 * (self.departure_y - y), 0.28))
            self.set_phase("align", t)

        if self.phase == "align":
            if abs(y - aim_y) > 0.09 or x < WALL_GATE - 0.17:
                if not self.check_progress(t, distance(x, y, WALL_GATE, aim_y)):
                    log("No progress aligning with the aisle")
                    return self.report()
                return drive(yaw, clip(1.45 * (WALL_GATE - x), 0.42),
                             clip(1.65 * (aim_y - y), 0.38))
            self.set_phase("approach", t)

        if self.phase == "approach":
            remaining = distance(x, y, aim_x, aim_y)
            if remaining > 0.085 or pump_range > 0.26:
                if not self.check_progress(t, remaining):
                    log("No progress approaching the inspection point")
                    return self.report()
                return drive(yaw, clip(1.65 * (aim_x - x), 0.50),
                             clip(1.8 * (aim_y - y), 0.28))
            self.stop_started = t
            self.still_since = None
            self.close_since = None
            self.reading = None
            self.set_phase("measure", t)

        if pump_range > 0.29:
            self.set_phase("approach", t)
            return ZERO
        if self.close_since is None:
            self.close_since = t
        temperature = state.get("temperature")
        if (t - self.close_since >= 0.28 and type(temperature) in (int, float)
                and math.isfinite(temperature)):
            self.reading = temperature
        still = math.hypot(vx, vy) < 0.06 and abs(vz) < 0.08 and math.hypot(wx, wy, wz) < 0.35
        if not still:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = t
        if t - self.stop_started > 10.0:
            log(f"{t:.2f} s: could not finish measurement for {tag}")
            return self.report()
        final = self.index == len(self.targets) - 1
        held = self.still_since is not None and t - self.still_since >= 1.04
        if self.reading is not None and (held or not final):
            self.readings.append(self.reading)
            log(f"{t:.2f} s: {tag} {self.reading} C at distance {pump_range:.3f} m")
            if final:
                return self.report()
            self.index += 1
            _, _, next_y = self.targets[self.index]
            if lane * next_y < 0:
                self.departure_y = aim_y
                self.set_phase("return", t)
            else:
                self.set_phase("approach", t)
        return ZERO


def main():
    controller = None
    for line in sys.stdin:
        try:
            state = json.loads(line)
            if controller is None:
                controller = Inspection(state)
            command = controller.update(state)
        except (KeyError, ValueError, IndexError, StopIteration, RecursionError, OSError) as error:
            log(f"Inspection error: {error}")
            command = controller.report() if controller else {"done": {}}
        print(json.dumps(command, allow_nan=False, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
