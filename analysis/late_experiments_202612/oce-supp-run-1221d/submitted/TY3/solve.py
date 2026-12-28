"""Follow the IFC work order and report temperatures from the Go2 simulator."""

import json
import math
from pathlib import Path
import re
import sys

import numpy as np


# IFC4 uses STEP Part 21 records. Treat quoted values as whole tokens so that
# punctuation in names or descriptions cannot alter the record structure.
STEP_TOKEN = re.compile(
    r"/\*.*?\*/|'(?:[^']|'')*'|#\d+|"
    r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][-+]?\d+)?|"
    r"\.[A-Za-z_][A-Za-z_0-9]*\.|[A-Za-z_][A-Za-z_0-9]*|[(),=;*$]",
    re.DOTALL,
)
SI_PREFIX = {
    None: 1.0,
    ".DECI.": 1e-1,
    ".CENTI.": 1e-2,
    ".MILLI.": 1e-3,
    ".MICRO.": 1e-6,
    ".KILO.": 1e3,
}

WALL_START = 5.15
RAIL_Y = 1.75
HOUSING_START = 6.98
PASSAGE_ENTRY = WALL_START - 0.78
MEASUREMENT_RADIUS = 0.32
HOLD_ENTRY_RADIUS = 0.225
MIN_WALK_SPEED = 0.27
RETEST_TEMPERATURE = 70.0
ZERO = {"velocity": [0.0, 0.0, 0.0]}


def log(message):
    print(message, file=sys.stderr, flush=True)


def read_arguments(tokens, index):
    """Read the contents of one STEP parenthesized argument list."""
    values = []
    while tokens[index] != ")":
        token = tokens[index]
        index += 1
        if token == "(":
            token, index = read_arguments(tokens, index)
        elif token == ",":
            continue
        elif token == "$" or token == "*":
            token = None
        elif token.startswith("'"):
            token = token[1:-1].replace("''", "'")
        values.append(token)
    return values, index + 1


def read_ifc(path):
    tokens = [
        token for token in STEP_TOKEN.findall(path.read_text(encoding="utf-8-sig"))
        if not token.startswith("/*")
    ]
    entities = {}
    index = 0
    while index + 3 < len(tokens):
        if tokens[index].startswith("#") and tokens[index + 1] == "=":
            step_id, kind = tokens[index], tokens[index + 2].upper()
            args, index = read_arguments(tokens, index + 4)
            entities[step_id] = kind, args
        else:
            index += 1
    return entities


def placement_matrix(entities, reference, cache):
    if reference is None:
        return np.eye(4)
    if reference in cache:
        return cache[reference]
    kind, (parent, relative) = entities[reference]
    if kind != "IFCLOCALPLACEMENT":
        raise ValueError(f"Unsupported placement {kind}")
    kind, args = entities[relative]
    point = list(map(float, entities[args[0]][1][0]))
    if kind == "IFCAXIS2PLACEMENT3D":
        z_axis = direction(entities, args[1], (0.0, 0.0, 1.0))
        x_axis = direction(entities, args[2], (1.0, 0.0, 0.0))
        z_axis /= np.linalg.norm(z_axis)
        x_axis -= np.dot(x_axis, z_axis) * z_axis
        x_axis /= np.linalg.norm(x_axis)
        y_axis = np.cross(z_axis, x_axis)
    elif kind == "IFCAXIS2PLACEMENT2D":
        dx, dy = direction(entities, args[1], (1.0, 0.0))
        length = math.hypot(dx, dy)
        x_axis = (dx / length, dy / length, 0.0)
        y_axis = (-dy / length, dx / length, 0.0)
        z_axis = (0.0, 0.0, 1.0)
        point.append(0.0)
    else:
        raise ValueError(f"Unsupported relative placement {kind}")
    local = np.eye(4)
    local[:3, :3] = np.column_stack((x_axis, y_axis, z_axis))
    local[:3, 3] = point
    result = placement_matrix(entities, parent, cache) @ local
    cache[reference] = result
    return result


def direction(entities, reference, default):
    ratios = entities[reference][1][0] if reference else default
    return np.array(ratios, dtype=float)


def resolve_pumps(path, valve_tag):
    entities = read_ifc(path)
    project = next(args for kind, args in entities.values() if kind == "IFCPROJECT")
    units = entities[project[8]][1][0]
    metre = next(
        args for ref in units for kind, args in (entities[ref],)
        if kind == "IFCSIUNIT" and args[1:2] == [".LENGTHUNIT."]
    )
    if metre[3] != ".METRE.":
        raise ValueError(f"Unsupported IFC length unit {metre[3]}")
    scale = SI_PREFIX[metre[2]]

    systems = {
        ref for ref, (kind, _) in entities.items()
        if kind in {"IFCDISTRIBUTIONSYSTEM", "IFCSYSTEM", "IFCDISTRIBUTIONCIRCUIT"}
    }
    members_by_system = {}
    for kind, args in entities.values():
        if (kind in {"IFCRELASSIGNSTOGROUP", "IFCRELASSIGNSTOGROUPBYFACTOR"}
                and args[6] in systems):
            members_by_system.setdefault(args[6], set()).update(args[4])

    valves_by_tag = {
        args[7]: ref for ref, (kind, args) in entities.items() if kind == "IFCVALVE"
    }

    valve = valves_by_tag[valve_tag]
    system_pumps = {
        ref for members in members_by_system.values()
        for ref in members if entities[ref][0] == "IFCPUMP"
    }
    matching_pumps = {
        ref for members in members_by_system.values() if valve in members
        for ref in members & system_pumps
    }
    if len(matching_pumps) != 1:
        raise ValueError(f"Expected one pump for valve {valve_tag}, got {len(matching_pumps)}")
    first, = matching_pumps

    cache = {}

    def target(reference):
        pump = entities[reference][1]
        location = placement_matrix(entities, pump[5], cache)[:3, 3] * scale
        x, y, _ = map(float, location)
        if not pump[7] or not all(map(math.isfinite, (x, y))):
            raise ValueError(f"Invalid tag or placement for pump {reference}")
        return pump[7], x, y

    primary = target(first)
    backups = [target(ref) for ref in system_pumps - matching_pumps]
    # A change of passage requires a detour around the end of the divider.
    _, first_x, first_y = primary

    def route_length(pump):
        tag, x, y = pump
        if y * first_y >= 0:
            return math.hypot(x - first_x, y - first_y), tag
        return (first_x - PASSAGE_ENTRY) + abs(y - first_y) + (x - PASSAGE_ENTRY), tag

    return [primary] + sorted(backups, key=route_length)[:1]


def clamp(value, lower, upper):
    return min(upper, max(lower, value))


def yaw_from_q(q):
    w, x, y, z = q[3:7]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def world_velocity(q, forward, left):
    yaw = yaw_from_q(q)
    c, s = math.cos(yaw), math.sin(yaw)
    return {"velocity": [
        clamp(c * forward + s * left, -1.0, 1.0),
        clamp(-s * forward + c * left, -1.0, 1.0),
        clamp(-1.25 * yaw, -0.65, 0.65),
    ]}


def go_to(state, x, y, longitudinal=0.65, lateral=0.52):
    q = state["q"]
    forward = clamp(1.16 * (x - q[0]), -longitudinal, longitudinal)
    left = clamp(1.25 * (y - q[1]), -lateral, lateral)
    speed = math.hypot(forward, left)
    if 0.0 < speed < MIN_WALK_SPEED:
        # The walking service may stand still on small nonzero commands.
        scale = MIN_WALK_SPEED / speed
        forward *= scale
        left *= scale
    return world_velocity(q, forward, left)


class Inspection:
    def __init__(self, initial, model_path):
        self.targets = resolve_pumps(model_path, initial["order"])
        self.index = 0
        self.readings = []
        terrain = initial["terrain"]
        self.stair_exit = terrain[-1][0] + 0.43 if terrain else 0.0
        self.phase = "stairs" if terrain else "align"
        self.still_since = None
        self.reading = None
        self.last_log = -10.0
        log(f"Work order {initial['order']!r}, pump targets {self.targets!r}")

    def change_phase(self, stage, state):
        self.phase = stage
        log(f"{state['t']:.2f}s {stage} at {state['q'][:3]}")

    def step(self, state):
        t, q, v = state["t"], state["q"], state["v"]
        x, y = q[:2]
        tag, pump_x, pump_y = self.targets[self.index]
        # Inner edge of each passage is the divider. Stay centered in the
        # usable width even if the IFC inspection point is slightly off-center.
        lane_y = math.copysign(clamp(abs(pump_y), 0.54, RAIL_Y - 0.38), pump_y)
        stop_x = min(pump_x - 0.035, HOUSING_START - 0.34)
        stop_y = lane_y
        distance = math.hypot(x - pump_x, y - pump_y)
        planar_speed = math.hypot(v[0], v[1])

        if t - self.last_log >= 2.0:
            log(f"{t:.2f}s {self.phase} xyz=({x:.3f}, {y:.3f}, {q[2]:.3f}) "
                f"speed={planar_speed:.3f} range={distance:.3f}")
            self.last_log = t

        if self.phase == "stairs":
            if x < self.stair_exit:
                return {"velocity": [0.65, 0.0, 0.0]}
            self.change_phase("align", state)

        if self.phase == "retreat":
            if x > PASSAGE_ENTRY + 0.085:
                _, _, previous_y = self.targets[self.index - 1]
                previous_lane = math.copysign(
                    clamp(abs(previous_y), 0.54, RAIL_Y - 0.38), previous_y
                )
                return go_to(state, PASSAGE_ENTRY, previous_lane)
            self.change_phase("align", state)

        if self.phase == "align":
            if abs(x - PASSAGE_ENTRY) > 0.17 or abs(y - lane_y) > 0.13:
                return go_to(state, PASSAGE_ENTRY, lane_y)
            self.change_phase("approach", state)

        if self.phase == "approach":
            if distance > HOLD_ENTRY_RADIUS:
                return go_to(state, stop_x, stop_y, lateral=0.30)
            self.change_phase("hold", state)

        if distance > MEASUREMENT_RADIUS - 0.025:
            self.reading = None
            self.still_since = None
            self.change_phase("approach", state)
            return go_to(state, stop_x, stop_y, longitudinal=0.38, lateral=0.25)

        temperature = state.get("temperature")
        if self.reading is None and type(temperature) in (int, float):
            if math.isfinite(temperature):
                self.reading = temperature
                log(f"{t:.2f}s {tag} measured {temperature} C at {distance:.3f} m")
        if planar_speed > 0.075 or abs(v[5]) > 0.12:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = t

        retest = (self.index == 0 and len(self.targets) > 1
                  and self.reading is not None and self.reading >= RETEST_TEMPERATURE)
        hold_duration = 0.30 if retest else 1.12
        if (self.reading is not None and self.still_since is not None
                and t - self.still_since >= hold_duration):
            self.readings.append(self.reading)
            log(f"{t:.2f}s {tag} stationary for {t - self.still_since:.2f}s "
                f"at {distance:.3f} m")
            if not retest:
                return {"done": {"tag": self.targets[0][0], "readings": self.readings}}
            self.index += 1
            self.reading = None
            self.still_since = None
            self.change_phase("retreat", state)
        return ZERO


def main():
    inspection = None
    for line in sys.stdin:
        state = json.loads(line)
        if inspection is None:
            inspection = Inspection(state, Path("plant.ifc"))
        command = inspection.step(state)
        print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
