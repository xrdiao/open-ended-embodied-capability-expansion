import json
import math
import re
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np


TOKEN = re.compile(
    r"\s+|/\*.*?\*/|'(?:''|[^'])*'|\"[^\"]*\"|"
    r"#[0-9]+|\.[A-Za-z_][A-Za-z_0-9]*\.|"
    r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][+-]?\d+)?|"
    r"[A-Za-z_][A-Za-z_0-9-]*|[(),;=$*]",
    re.S,
)


STEP_ESCAPE = re.compile(
    r"\\X2\\([0-9A-Fa-f]+)\\X0\\|\\X4\\([0-9A-Fa-f]+)\\X0\\|"
    r"\\X\\([0-9A-Fa-f]{2})|\\\\"
)


def decode_string(token):
    def substitute(match):
        utf16, utf32, byte = match.groups()
        if utf16 is not None:
            return bytes.fromhex(utf16).decode("utf-16-be")
        if utf32 is not None:
            return bytes.fromhex(utf32).decode("utf-32-be")
        if byte is not None:
            return chr(int(byte, 16))
        return "\\"

    return STEP_ESCAPE.sub(substitute, token[1:-1].replace("''", "'"))


def read_ifc(path):
    tokens = iter(
        token for token in TOKEN.findall(Path(path).read_text(encoding="utf-8-sig"))
        if not token.isspace() and not token.startswith("/*")
    )

    def arguments():
        values = []
        for token in tokens:
            if token == ")":
                return tuple(values)
            if token == ",":
                continue
            if token == "(":
                values.append(arguments())
            elif token.startswith("'"):
                values.append(decode_string(token))
            elif token.startswith("#"):
                values.append(int(token[1:]))
            elif token in ("$", "*"):
                values.append(None)
            elif token.startswith(".") and token.endswith("."):
                values.append(token.upper())
            elif token[0] in "+-.0123456789":
                values.append(float(token))
            else:
                value = token.upper()
                if next(tokens) != "(":
                    raise ValueError("Malformed IFC typed parameter")
                values.append((value, arguments()))
        raise ValueError("Unterminated IFC parameter list")

    entities = {}
    for token in tokens:
        if not token.startswith("#"):
            continue
        if next(tokens) != "=":
            raise ValueError("Malformed IFC entity")
        kind = next(tokens).upper()
        if next(tokens) != "(":
            raise ValueError("Malformed IFC entity")
        entities[int(token[1:])] = (kind, arguments())
    return entities


PREFIX_EXPONENTS = dict(zip(
    ("EXA", "PETA", "TERA", "GIGA", "MEGA", "KILO", "HECTO", "DECA",
     "DECI", "CENTI", "MILLI", "MICRO", "NANO", "PICO", "FEMTO", "ATTO"),
    (18, 15, 12, 9, 6, 3, 2, 1, -1, -2, -3, -6, -9, -12, -15, -18),
))


def resolve_pumps(order):
    entities = read_ifc("plant.ifc")

    def fields(ref):
        return entities[ref][1]

    def unit_scale(ref):
        kind, args = entities[ref]
        if kind == "IFCSIUNIT" and args[3] == ".METRE.":
            return 1.0 if args[2] is None else 10.0 ** PREFIX_EXPONENTS[args[2].strip(".")]
        if kind == "IFCCONVERSIONBASEDUNIT":
            quantity, base = fields(args[3])
            return float(quantity[1][0]) * unit_scale(base)
        raise ValueError(f"Unsupported IFC length unit {kind}")

    project = next(args for kind, args in entities.values() if kind == "IFCPROJECT")
    scale = next(
        unit_scale(ref) for ref in fields(project[8])[0]
        if fields(ref)[1] == ".LENGTHUNIT."
    )

    def vector(ref, default):
        if ref is None:
            return np.array(default, dtype=float)
        coords = fields(ref)[0]
        return np.array((*coords, *((0.0,) * (3 - len(coords)))), dtype=float)

    def normalize(vec):
        return vec / np.linalg.norm(vec)

    @lru_cache(maxsize=None)
    def placement(ref):
        if ref is None:
            return np.eye(3), np.zeros(3)
        kind, args = entities[ref]
        if kind != "IFCLOCALPLACEMENT":
            raise ValueError(f"Unsupported IFC placement {kind}")
        parent, axis = args
        kind, args = entities[axis]
        origin = vector(args[0], (0, 0, 0)) * scale
        if kind == "IFCAXIS2PLACEMENT3D":
            z = normalize(vector(args[1], (0, 0, 1)))
            x_hint = vector(args[2], (1, 0, 0))
            if args[2] is None and abs(z[0]) > 0.999999:
                x_hint = np.array((0, 1, 0))
        elif kind == "IFCAXIS2PLACEMENT2D":
            z = np.array((0, 0, 1))
            x_hint = vector(args[1], (1, 0, 0))
        else:
            raise ValueError(f"Unsupported IFC axis placement {kind}")
        y = normalize(np.cross(z, x_hint))
        x = np.cross(y, z)
        matrix = np.column_stack((x, y, z))
        parent_matrix, parent_origin = placement(parent)
        return parent_matrix @ matrix, parent_matrix @ origin + parent_origin

    systems = {
        args[2]: ref for ref, (kind, args) in entities.items()
        if kind in ("IFCDISTRIBUTIONSYSTEM", "IFCDISTRIBUTIONCIRCUIT")
    }
    members = {}
    for kind, args in entities.values():
        if kind in ("IFCRELASSIGNSTOGROUP", "IFCRELASSIGNSTOGROUPBYFACTOR"):
            members.setdefault(args[6], set()).update(args[4])

    names = [order] if isinstance(order, str) else order
    pumps = []
    for name in names:
        (ref,) = (ref for ref in members[systems[name]] if entities[ref][0] == "IFCPUMP")
        args = fields(ref)
        pumps.append((args[7], tuple(map(float, placement(args[5])[1]))))
    return pumps


def clamp(value, limit=1.0):
    return max(-limit, min(limit, value))


def heading(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


STOP = {"velocity": [0.0, 0.0, 0.0]}
CROSSING_X = 4.53
WALL_X = 5.15
SHELL_X = 6.98
SENSOR_RADIUS = 0.32


def log(*args):
    print(*args, file=sys.stderr, flush=True)


class Mission:
    def __init__(self, frame):
        self.pumps = resolve_pumps(frame["order"])
        self.stair_exit_x = max((step[0] for step in frame["terrain"]), default=0.0)
        self.readings = []
        self.waypoints = []
        self.stop_started = None
        self.still_since = None
        self.reading = None
        self.approach_margin = 0.09
        self.set_route(frame["q"])
        log("Requested pumps", self.pumps)

    def set_route(self, q):
        pump_x, pump_y, _ = self.pumps[len(self.readings)][1]
        lane_y = math.copysign(max(0.53, min(1.33, abs(pump_y))), pump_y)
        self.target = (pump_x, pump_y)
        self.waypoints = []

        # Finish climbing straight ahead. Switch sides with the full body
        # clear of the partition and complete the shift before advancing.
        entry_x = min(4.20, max(4.05, self.stair_exit_x + 0.70))
        if q[0] < entry_x - 0.15:
            self.waypoints.append((entry_x, 0.0))
        if q[0] > CROSSING_X and q[1] * lane_y <= 0:
            self.waypoints.append((CROSSING_X, q[1]))
        if q[0] < WALL_X - 0.35 or q[1] * lane_y <= 0:
            self.waypoints.append((CROSSING_X, lane_y))

        self.waypoints.append((min(pump_x - self.approach_margin, SHELL_X - 0.43), lane_y))

    def report(self):
        return {"done": {"tag": self.pumps[0][0], "readings": self.readings}}

    def update(self, frame):
        q, v, t = frame["q"], frame["v"], frame["t"]
        x, y = q[:2]
        if t >= 149.90:
            log("Simulation deadline reached", self.readings)
            return self.report()

        goal_x, goal_y = self.waypoints[0]
        goal_distance = math.hypot(goal_x - x, goal_y - y)
        final_leg = len(self.waypoints) == 1
        if not final_leg and goal_distance < 0.13:
            self.waypoints.pop(0)
            goal_x, goal_y = self.waypoints[0]
            goal_distance = math.hypot(goal_x - x, goal_y - y)
            final_leg = len(self.waypoints) == 1

        pump_distance = math.hypot(self.target[0] - x, self.target[1] - y)
        sensor_value = frame.get("temperature")
        can_read = (
            pump_distance < SENSOR_RADIUS
            and type(sensor_value) in (int, float) and math.isfinite(sensor_value)
        )
        if (final_leg and self.stop_started is None
                and (can_read or (goal_distance < 0.11 and pump_distance < 0.26))):
            self.stop_started = t
            log(f"Stopping at t={t:.2f}, x={x:.3f}, y={y:.3f}")

        if self.stop_started is not None:
            if can_read:
                self.reading = sensor_value
            if pump_distance < SENSOR_RADIUS and math.hypot(*v[:2]) <= 0.095:
                if self.still_since is None:
                    self.still_since = t
                if self.reading is not None and t - self.still_since >= 1.10:
                    log(f"Measured {self.reading} C after {t - self.still_since:.2f} s stationary")
                    self.readings.append(self.reading)
                    if len(self.readings) == len(self.pumps):
                        return self.report()
                    self.stop_started = self.still_since = self.reading = None
                    self.approach_margin = 0.09
                    self.set_route(q)
                    return STOP
            else:
                self.still_since = None
            if pump_distance < SENSOR_RADIUS and (self.reading is not None or t - self.stop_started < 2.0):
                return STOP
            # If contact settles outside the sensing area, advance the
            # stopping point while preserving the clearance from the shell.
            self.stop_started = self.still_since = self.reading = None
            self.approach_margin = 0.0
            self.set_route(q)
            return STOP

        yaw = heading(q)
        vx = clamp(1.8 * (goal_x - x), 0.65)
        vy = clamp(1.8 * (goal_y - y), 0.45)
        c, s = math.cos(yaw), math.sin(yaw)
        return {"velocity": [clamp(c * vx + s * vy), clamp(-s * vx + c * vy), clamp(-2 * yaw)]}


def main():
    mission = None
    for line in sys.stdin:
        frame = json.loads(line)
        if mission is None:
            mission = Mission(frame)
        command = mission.update(frame)
        print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
