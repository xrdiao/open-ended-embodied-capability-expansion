import json
import math
import re
import sys
from pathlib import Path

import numpy as np


# STEP Part 21 records use single-quoted strings with doubled apostrophes.
STEP_TOKEN = re.compile(r"'(?:[^']|'')*'|/\*.*?\*/|[#A-Za-z0-9_.+\-]+|[^\s]", re.S)
SI_PREFIX = {
    "EXA": 1e18, "PETA": 1e15, "TERA": 1e12, "GIGA": 1e9,
    "MEGA": 1e6, "KILO": 1e3, "HECTO": 1e2, "DECA": 1e1,
    "DECI": 1e-1, "CENTI": 1e-2, "MILLI": 1e-3, "MICRO": 1e-6,
    "NANO": 1e-9, "PICO": 1e-12, "FEMTO": 1e-15, "ATTO": 1e-18,
}


def read_ifc(path):
    tokens = [
        token for token in STEP_TOKEN.findall(path.read_text(encoding="utf-8-sig"))
        if not token.startswith("/*")
    ]

    def sequence(index):
        values = []
        while tokens[index] != ")":
            token = tokens[index]
            if token == ",":
                index += 1
                continue
            if token == "(":
                value, index = sequence(index + 1)
                values.append(value)
                continue
            if index + 1 < len(tokens) and tokens[index + 1] == "(":
                value, index = sequence(index + 2)
                values.append((token.upper(), value))
                continue
            values.append(token)
            index += 1
        return values, index + 1

    entities = {}
    index = 0
    while index + 3 < len(tokens):
        if tokens[index].startswith("#") and tokens[index + 1] == "=":
            entity = tokens[index]
            kind = tokens[index + 2].upper()
            attributes, index = sequence(index + 4)
            entities[entity] = (kind, attributes)
        else:
            index += 1
    return entities


def step_string(token):
    value = token[1:-1].replace("''", "'")
    value = re.sub(
        r"\\X([24])\\([\dA-Fa-f]+)\\X0\\",
        lambda match: bytes.fromhex(match[2]).decode(
            "utf-16-be" if match[1] == "2" else "utf-32-be"
        ),
        value,
    )
    return re.sub(r"\\X\\([\dA-Fa-f]{2})", lambda m: chr(int(m[1], 16)), value)


def pumps_for_order(order, path=Path("plant.ifc")):
    entities = read_ifc(path)
    system_types = {"IFCSYSTEM", "IFCDISTRIBUTIONSYSTEM", "IFCDISTRIBUTIONCIRCUIT"}
    systems = {
        ref: set() for ref, (kind, _) in entities.items() if kind in system_types
    }

    def unit_scale(ref):
        kind, attributes = entities[ref]
        if kind == "IFCSIUNIT" and attributes[3].upper() == ".METRE.":
            prefix = attributes[2].strip(".").upper()
            return 1.0 if prefix == "$" else SI_PREFIX[prefix]
        if kind == "IFCCONVERSIONBASEDUNIT":
            value_with_unit = entities[attributes[3]][1]
            return float(value_with_unit[0][1][0]) * unit_scale(value_with_unit[1])
        raise ValueError(f"Unsupported IFC length unit {kind}")

    scale = 1.0
    project = next((attributes for kind, attributes in entities.values()
                    if kind == "IFCPROJECT"), None)
    if project is not None and project[8] != "$":
        units = entities[project[8]][1][0]
        for ref in units:
            if entities[ref][1][1].upper() == ".LENGTHUNIT.":
                scale = unit_scale(ref)
                break

    def vector(ref, default):
        if ref == "$":
            return np.array(default, dtype=float)
        coordinates = [float(value) for value in entities[ref][1][0]]
        return np.array(coordinates + [0.0] * (3 - len(coordinates)))

    def placement(ref):
        if ref == "$":
            return np.eye(4)
        parent, axes = entities[ref][1]
        kind, attributes = entities[axes]
        transform = np.eye(4)
        transform[:3, 3] = vector(attributes[0], (0, 0, 0)) * scale
        if kind == "IFCAXIS2PLACEMENT2D":
            z_axis = np.array([0., 0., 1.])
            x_axis = vector(attributes[1], (1, 0, 0))
        else:
            z_axis = vector(attributes[1], (0, 0, 1))
            x_axis = vector(attributes[2], (1, 0, 0))
        z_axis /= np.linalg.norm(z_axis)
        y_axis = np.cross(z_axis, x_axis)
        y_axis /= np.linalg.norm(y_axis)
        x_axis = np.cross(y_axis, z_axis)
        transform[:3, :3] = np.column_stack((x_axis, y_axis, z_axis))
        return placement(parent) @ transform

    for kind, attributes in entities.values():
        if kind not in ("IFCRELASSIGNSTOGROUP", "IFCRELASSIGNSTOGROUPBYFACTOR"):
            continue
        if attributes[6] in systems:
            systems[attributes[6]].update(attributes[4])

    pumps = {}
    for members in systems.values():
        pump_refs = [ref for ref in members if entities[ref][0] == "IFCPUMP"]
        if len(pump_refs) != 1:
            continue
        for ref in members:
            kind, valve = entities[ref]
            if kind == "IFCVALVE" and valve[7] != "$":
                pumps.setdefault(step_string(valve[7]), set()).add(pump_refs[0])

    if isinstance(order, dict):
        keys = ("valve_tags", "valves", "valve_tag", "valve", "tags", "tag")
        order = next((order[key] for key in keys if key in order), None)
    if isinstance(order, str):
        order = [order]
    if not order:
        raise ValueError("The work order contains no valve tags")
    def target(ref):
        pump = entities[ref][1]
        position = placement(pump[5])[:3, 3]
        return (step_string(pump[7]), *position.tolist())

    ordered_refs = []
    for valve_tag in order:
        if isinstance(valve_tag, dict):
            valve_tag = valve_tag.get("valve_tag", valve_tag.get("tag"))
        pump_refs = pumps.get(valve_tag, ())
        if len(pump_refs) != 1:
            raise ValueError(f"Expected one pump for valve {valve_tag!r}")
        ref = next(iter(pump_refs))
        if ref not in ordered_refs:
            ordered_refs.append(ref)

    first_ref = ordered_refs[0]
    first = target(first_ref)
    if len(ordered_refs) > 1:
        return first, target(ordered_refs[1])

    # A single-valve order identifies the primary pump. The other pump is in the model.
    alternatives = (
        target(ref) for ref, (kind, attributes) in entities.items()
        if kind == "IFCPUMP" and ref != first_ref and attributes[7] != "$"
    )
    second = min(alternatives, key=lambda pump: (math.dist(first[1:3], pump[1:3]), pump[0]),
                 default=None)
    return first, second


STOP = {"velocity": [0.0, 0.0, 0.0]}
DIVIDER_START = 5.15
TURN_X = 4.42
DIVIDER_CLEAR_X = 4.60
HOUSING_CLEAR_X = 6.56
LANE_MIN_Y = 0.38
LANE_MAX_Y = 1.44
SAMPLE_RADIUS = 0.30
SAMPLE_DWELL = 0.30
PARK_DWELL = 1.14
RECHECK_TEMPERATURE = 70.0


def clamp(value, magnitude):
    return max(-magnitude, min(magnitude, value))


def log(*values):
    print(*values, file=sys.stderr, flush=True)


class Inspector:
    def __init__(self, state):
        self.pumps = pumps_for_order(state["order"])
        terrain = state["terrain"]
        self.top = max((edge for edge, _ in terrain), default=0.0)
        self.index = 0
        self.readings = []
        self.phase = "stairs"
        self.inside_since = None
        self.still_since = None
        self.temperature = None
        self.parking = False
        self.retreat_y = None
        self.tick = 0
        log("Targets", self.pumps, "terrain", terrain)

    def step(self, state):
        self.tick += 1
        t = state["t"]
        x, y, z, qw, qx, qy, qz = state["q"][:7]
        vx, vy, vz, wx, wy, wz = state["v"][:6]
        yaw = math.atan2(2 * (qw*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz))
        pitch = math.asin(clamp(2 * (qw*qy - qz*qx), 1.0))
        tag, px, py, _ = self.pumps[self.index]
        tx = min(px, HOUSING_CLEAR_X)
        side = math.copysign(1.0, py)
        ty = side * max(LANE_MIN_Y, min(LANE_MAX_Y, abs(py)))
        lane = side * max(0.66, min(1.28, abs(ty)))
        if self.tick % 50 == 1:
            log(f"{t:.2f} {self.phase} p=({x:.3f},{y:.3f},{z:.3f}) "
                f"v=({vx:.2f},{vy:.2f}) pitch={pitch:.2f} yaw={yaw:.2f}")

        if self.phase == "stairs" and x >= self.top + 0.56:
            self.phase = "align"
        if self.phase == "retreat" and x <= DIVIDER_CLEAR_X:
            self.phase = "align"
        if self.phase == "align" and abs(y - lane) < 0.12:
            self.phase = "approach"

        if self.phase == "stairs":
            fx = 0.82
            fy = clamp(-1.4*y, 0.22)
        elif self.phase == "retreat":
            # Back out along the previous lane before moving across the divider.
            fx = clamp(2.0*(TURN_X-x), 0.60)
            fy = clamp(1.6*(self.retreat_y-y), 0.30)
        elif self.phase == "align":
            fx = clamp(1.6*(TURN_X-x), 0.52)
            fy = clamp(1.8*(lane-y), 0.47)
        else:
            distance = math.hypot(x - px, y - py)
            active_temperature = state.get("temperature")
            if distance <= SAMPLE_RADIUS:
                if self.inside_since is None:
                    self.inside_since = t
                if (t - self.inside_since + 1e-9 >= 0.26
                        and type(active_temperature) in (int, float)
                        and math.isfinite(active_temperature)):
                    self.temperature = active_temperature
            else:
                self.inside_since = None
                self.temperature = None
            near_clearance_goal = math.hypot(x - tx, y - ty) <= 0.05
            if distance <= 0.18 or (distance <= 0.27 and near_clearance_goal):
                self.parking = True
            elif distance > 0.29:
                self.parking = False
            if (self.parking and distance <= SAMPLE_RADIUS
                    and math.hypot(vx, vy, vz) < 0.08
                    and math.hypot(wx, wy, wz) < 0.20):
                if self.still_since is None:
                    self.still_since = t
            else:
                self.still_since = None

            if (self.temperature is not None and self.inside_since is not None
                    and t - self.inside_since >= SAMPLE_DWELL
                    and self.still_since is not None and t - self.still_since >= PARK_DWELL):
                self.readings.append(self.temperature)
                log(f"Measured {tag} at {t:.2f}: {self.temperature} deg C; "
                    f"parked {t - self.still_since:.2f} s at ({x:.3f},{y:.3f})")
                if self.index == 1 or self.temperature < RECHECK_TEMPERATURE:
                    return {"done": {"tag": self.pumps[0][0], "readings": self.readings}}
                if self.pumps[1] is None:
                    raise ValueError("The first pump needs a recheck but the IFC contains no other pump")
                self.retreat_y = ty
                self.index += 1
                self.phase = "retreat"
                self.inside_since = self.still_since = self.temperature = None
                self.parking = False
                return STOP
            if self.parking:
                return STOP
            goal_y = lane if x < DIVIDER_START - 0.15 else ty
            fx = clamp(1.55*(tx-x) - 0.20*vx, 0.60)
            fy = clamp(1.65*(goal_y-y) - 0.20*vy, 0.36)

        c, s = math.cos(yaw), math.sin(yaw)
        return {"velocity": [clamp(c*fx + s*fy, 1.0), clamp(-s*fx + c*fy, 1.0),
                             clamp(-2.0*yaw, 0.80)]}


def main():
    controller = None
    for line in sys.stdin:
        state = json.loads(line)
        if controller is None:
            controller = Inspector(state)
        command = controller.step(state)
        print(json.dumps(command, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
