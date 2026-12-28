"""Resolve a pump inspection order and execute it through the Go2 device API."""

from functools import lru_cache
import json
import math
from pathlib import Path
import re
import sys


# STEP statements may span lines. Strings can contain delimiters and doubled quotes.
STEP_TOKEN = re.compile(
    r"/\*[\s\S]*?\*/|'(?:[^']|'')*'|\"[^\"]*\"|#\d+|[A-Za-z_][A-Za-z_0-9]*|[^\s]",
)
STEP_NUMBER = re.compile(r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][+-]?\d+)?")


def read_ifc(path):
    source = path.read_text(encoding="utf-8-sig")
    entities = {}
    # Remove comments while preserving quoted delimiters.
    source = re.sub(
        r"/\*[\s\S]*?\*/|[^/'\"]+|'(?:[^']|'')*'|\"[^\"]*\"|.",
        lambda match: " " if match[0].startswith("/*") else match[0],
        source,
        flags=re.DOTALL,
    )
    statements = re.finditer(r"(?:[^;'\"]|'(?:[^']|'')*'|\"[^\"]*\")+", source)
    for statement in statements:
        match = re.fullmatch(r"\s*(#\d+)\s*=\s*(\w+)\s*\((.*)\)\s*", statement[0], re.S)
        if match:
            reference, kind, fields = match.groups()
            entities[reference] = kind.upper(), split_fields(fields)
    return entities


def split_fields(fields):
    items = []
    depth = 0
    start = 0
    for token in STEP_TOKEN.finditer(fields):
        if token[0] == "(":
            depth += 1
        elif token[0] == ")":
            depth -= 1
        elif token[0] == "," and depth == 0:
            items.append(fields[start:token.start()].strip())
            start = token.end()
    if fields.strip():
        items.append(fields[start:].strip())
    return items


def aggregate(field):
    if not (field.startswith("(") and field.endswith(")")):
        raise ValueError(f"Invalid STEP aggregate {field}")
    return split_fields(field[1:-1])


def ifc_string(field):
    if not (field.startswith("'") and field.endswith("'")):
        return None

    def decode(match):
        encoding = "utf-16-be" if match[1] == "2" else "utf-32-be"
        return bytes.fromhex(match[2]).decode(encoding)

    value = field[1:-1].replace("''", "'")
    value = re.sub(r"\\X([24])\\([0-9A-Fa-f]+)\\X0\\", decode, value)
    return re.sub(r"\\X\\([0-9A-Fa-f]{2})", lambda m: chr(int(m[1], 16)), value)


def vector(field):
    parts = aggregate(field)
    if not all(STEP_NUMBER.fullmatch(item) for item in parts):
        raise ValueError(f"Invalid STEP coordinates {field}")
    return tuple(float(item) for item in parts)


def unit(vector):
    length = math.hypot(*vector)
    if length == 0:
        raise ValueError("Zero IFC axis")
    return tuple(value / length for value in vector)


def dot(left, right):
    return sum(a * b for a, b in zip(left, right))


def cross(left, right):
    a, b, c = left
    d, e, f = right
    return b * f - c * e, c * d - a * f, a * e - b * d


def rotate(basis, point):
    return tuple(dot(row, point) for row in zip(*basis))


def length_scale(entities):
    project = next(fields for kind, fields in entities.values() if kind == "IFCPROJECT")
    assignment = entities[project[8]][1]
    prefixes = {
        "EXA": 18, "PETA": 15, "TERA": 12, "GIGA": 9, "MEGA": 6, "KILO": 3,
        "HECTO": 2, "DECA": 1, "$": 0, "DECI": -1, "CENTI": -2, "MILLI": -3,
        "MICRO": -6, "NANO": -9, "PICO": -12, "FEMTO": -15, "ATTO": -18,
    }

    def scale(reference):
        kind, fields = entities[reference]
        if kind == "IFCSIUNIT" and fields[3] == ".METRE.":
            return 10.0 ** prefixes[fields[2].strip(".")]
        if kind == "IFCCONVERSIONBASEDUNIT":
            value, base = entities[fields[3]][1]
            return float(value[value.index("(") + 1:-1]) * scale(base)
        raise ValueError(f"Unsupported IFC length unit {kind}")

    reference = next(
        ref for ref in aggregate(assignment[0]) if entities[ref][1][1] == ".LENGTHUNIT."
    )
    return scale(reference)


def order_names(order):
    if isinstance(order, dict):
        order = next((order[key] for key in ("Name", "names", "systems") if key in order), None)
    if isinstance(order, str):
        return [order]
    if not isinstance(order, list) or not order:
        raise ValueError("Expected a distribution system Name or an ordered list of Names")
    names = [item.get("Name") if isinstance(item, dict) else item for item in order]
    if not all(isinstance(name, str) for name in names):
        raise ValueError("Each ordered distribution system must have a Name")
    return names


def resolve_pumps(order, path=Path("plant.ifc")):
    names = order_names(order)
    entities = read_ifc(path)
    scale = length_scale(entities)

    @lru_cache(maxsize=None)
    def placement(ref):
        if ref == "$":
            return (0.0, 0.0, 0.0), ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        kind, (parent, relative) = entities[ref]
        if kind != "IFCLOCALPLACEMENT":
            raise ValueError(f"Unsupported pump placement {kind}")
        kind, fields = entities[relative]
        position = vector(entities[fields[0]][1][0])
        if kind == "IFCAXIS2PLACEMENT3D":
            vertical = unit(vector(entities[fields[1]][1][0])) if fields[1] != "$" else (0, 0, 1)
            if fields[2] != "$":
                forward = vector(entities[fields[2]][1][0])
            else:
                forward = (0, 1, 0) if abs(vertical[0]) > 0.99 else (1, 0, 0)
            left = unit(cross(vertical, forward))
            forward = cross(left, vertical)
        elif kind == "IFCAXIS2PLACEMENT2D":
            forward = (*unit(vector(entities[fields[1]][1][0])), 0) if fields[1] != "$" else (1, 0, 0)
            left, vertical = (-forward[1], forward[0], 0), (0, 0, 1)
            position = (*position, 0)
        else:
            raise ValueError(f"Unsupported relative pump placement {kind}")
        origin, basis = placement(parent)
        offset = rotate(basis, position)
        return (
            tuple(a + b for a, b in zip(origin, offset)),
            tuple(rotate(basis, axis) for axis in (forward, left, vertical)),
        )

    pumps = []
    for name in names:
        systems = {
            ref for ref, (kind, fields) in entities.items()
            if kind in ("IFCDISTRIBUTIONSYSTEM", "IFCDISTRIBUTIONCIRCUIT")
            and ifc_string(fields[2]) == name
        }
        if len(systems) != 1:
            raise ValueError(f"Expected one distribution system named {name!r}")
        members = {
            ref
            for kind, fields in entities.values()
            if kind in ("IFCRELASSIGNSTOGROUP", "IFCRELASSIGNSTOGROUPBYFACTOR")
            and fields[6] in systems
            for ref in aggregate(fields[4])
            if entities[ref][0] == "IFCPUMP"
        }
        if len(members) != 1:
            raise ValueError(f"Expected one pump assigned to {name!r}")
        pump = entities[members.pop()][1]
        tag = ifc_string(pump[7])
        if tag is None:
            raise ValueError(f"Missing pump Tag for {name!r}")
        position, _ = placement(pump[5])
        pumps.append((tag, tuple(value * scale for value in position)))
    return pumps


WALL_START_X = 5.15
CROSSOVER_X = WALL_START_X - 0.70
EQUIPMENT_START_X = 6.98
EQUIPMENT_CLEARANCE = 0.40
INNER_LANE_Y = 0.58
OUTER_LANE_Y = 1.22
ARRIVAL_RADIUS = 0.27
REPOSITION_RADIUS = 0.31
SENSOR_DWELL = 0.28
FINAL_STOP = 1.04
STAND = {"velocity": [0.0, 0.0, 0.0]}


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_angle(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def position_command(state, goal, max_x=0.55, gain=1.55):
    q = state["q"]
    x, y = q[:2]
    gx, gy = goal
    forward = clamp(gain * (gx - x), max_x)
    left = clamp(1.65 * (gy - y), 0.32)
    yaw = yaw_angle(q)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return {"velocity": [
        cosine * forward + sine * left,
        -sine * forward + cosine * left,
        clamp(-2.2 * yaw, 0.60),
    ]}


def stop_point(point):
    x, y, _ = point
    return (
        min(x - 0.06, EQUIPMENT_START_X - EQUIPMENT_CLEARANCE),
        math.copysign(min(OUTER_LANE_Y, max(INNER_LANE_Y, abs(y))), y),
    )


class Inspection:
    def __init__(self, state):
        self.pumps = resolve_pumps(state["order"])
        self.readings = []
        self.waypoints = [(CROSSOVER_X, 0.0)]
        self.set_target(0)
        self.next_log = 0.0

    def set_target(self, index, previous_lane=None):
        self.tag, self.point = self.pumps[index]
        self.goal = stop_point(self.point)
        lane = self.goal[1]
        if previous_lane is None:
            self.waypoints.append((CROSSOVER_X, lane))
        elif lane * previous_lane < 0:
            # Back out along the current lane before crossing the wall line.
            self.waypoints.extend([(CROSSOVER_X, previous_lane), (CROSSOVER_X, lane)])
        self.arrived_at = None
        self.still_since = None
        self.temperature = None
        print(f"Inspecting {self.tag} at {self.point}, aiming for {self.goal}", file=sys.stderr)

    def report(self):
        return {"done": {"tag": self.pumps[0][0], "readings": self.readings}}

    def step(self, state):
        t = state["t"]
        x, y, z = state["q"][:3]
        if t >= self.next_log:
            print(
                f"t={t:.2f} pos=({x:.3f}, {y:.3f}, {z:.3f}) "
                f"next={self.waypoints[0] if self.waypoints else self.goal} "
                f"temperature={state.get('temperature')!r}",
                file=sys.stderr,
            )
            self.next_log = t + 4.0
        if t >= 149.94:
            print(f"Time limit reached while inspecting {self.tag}", file=sys.stderr)
            return self.report()

        while self.waypoints:
            gx, gy = self.waypoints[0]
            if abs(gx - x) > 0.09 or abs(gy - y) > 0.085:
                return position_command(state, (gx, gy))
            self.waypoints.pop(0)

        distance = math.hypot(x - self.point[0], y - self.point[1])
        goal_error = math.hypot(x - self.goal[0], y - self.goal[1])
        if self.arrived_at is not None and distance > REPOSITION_RADIUS:
            self.arrived_at = self.still_since = self.temperature = None

        if self.arrived_at is None:
            if goal_error > 0.12 or distance > ARRIVAL_RADIUS:
                return position_command(state, self.goal, max_x=0.49, gain=1.8)
            # The walking service has a low-speed deadband. Stop inside the
            # measuring area instead of driving to the exact placement point.
            self.arrived_at = t

        temperature = state.get("temperature")
        if (
            t - self.arrived_at >= SENSOR_DWELL
            and isinstance(temperature, (float, int))
            and not isinstance(temperature, bool)
            and math.isfinite(temperature)
        ):
            self.temperature = temperature

        speed = math.hypot(*state["v"][:3])
        angular_speed = math.hypot(*state["v"][3:6])
        if speed > 0.075 or angular_speed > 0.25:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = t

        final = len(self.readings) + 1 == len(self.pumps)
        required_stop = FINAL_STOP if final else SENSOR_DWELL
        if self.temperature is not None and self.still_since is not None:
            stopped_for = t - self.still_since
            if stopped_for >= required_stop:
                self.readings.append(self.temperature)
                print(
                    f"Measured {self.tag}: {self.temperature} C at t={t:.2f}, "
                    f"distance={distance:.3f} m, stationary={stopped_for:.2f} s",
                    file=sys.stderr,
                )
                if final:
                    return self.report()
                self.set_target(len(self.readings), previous_lane=self.goal[1])
        return STAND


def main():
    inspection = None
    for line in sys.stdin:
        try:
            state = json.loads(line)
            if inspection is None:
                inspection = Inspection(state)
            command = inspection.step(state)
        except (KeyError, ValueError, StopIteration, OSError) as error:
            print(f"Inspection failed: {error}", file=sys.stderr)
            command = {"done": {}}
        print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)
        if "done" in command:
            return


if __name__ == "__main__":
    main()
