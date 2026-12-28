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
        ref: step_string(attributes[2])
        for ref, (kind, attributes) in entities.items()
        if kind in system_types and attributes[2] != "$"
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

    pumps = {}
    for kind, attributes in entities.values():
        if kind not in ("IFCRELASSIGNSTOGROUP", "IFCRELASSIGNSTOGROUPBYFACTOR"):
            continue
        if attributes[6] not in systems:
            continue
        for ref in attributes[4]:
            product_kind, product = entities[ref]
            if product_kind == "IFCPUMP":
                position = placement(product[5])[:3, 3]
                pumps[systems[attributes[6]]] = (step_string(product[7]), *position.tolist())

    if isinstance(order, dict):
        order = order.get("systems", order.get("system"))
    if isinstance(order, str):
        order = [order]
    return [pumps[name] for name in order]


STOP = {"velocity": [0.0, 0.0, 0.0]}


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
        self.tick = 0
        log("Targets", self.pumps, "terrain", terrain)

    def step(self, state):
        self.tick += 1
        t = state["t"]
        x, y, z, qw, qx, qy, qz = state["q"][:7]
        vx, vy = state["v"][:2]
        yaw = math.atan2(2 * (qw*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz))
        pitch = math.asin(clamp(2 * (qw*qy - qz*qx), 1.0))
        tag, px, py, _ = self.pumps[self.index]
        tx = min(px, 6.56)
        ty = clamp(py, 1.44)
        side = math.copysign(1.0, py)
        lane = side * max(0.66, min(1.28, abs(ty)))
        if self.tick % 50 == 1:
            log(f"{t:.2f} {self.phase} p=({x:.3f},{y:.3f},{z:.3f}) "
                f"v=({vx:.2f},{vy:.2f}) pitch={pitch:.2f} yaw={yaw:.2f}")

        if self.phase == "stairs" and x >= self.top + 0.56:
            self.phase = "align"
        if self.phase == "retreat" and x <= 4.62:
            self.phase = "align"
        if self.phase == "align" and abs(y - lane) < 0.12:
            self.phase = "approach"

        if self.phase == "stairs":
            fx = 0.82
            fy = clamp(-1.4*y, 0.22)
        elif self.phase == "retreat":
            # Keep moving until the whole robot has cleared the divider.
            old_lane = clamp(self.pumps[self.index - 1][2], 1.44)
            fx = clamp(2.0*(4.42-x), 0.60)
            fy = clamp(1.6*(old_lane-y), 0.30)
        elif self.phase == "align":
            fx = clamp(1.6*(4.42-x), 0.52)
            fy = clamp(1.8*(lane-y), 0.47)
        else:
            distance = math.hypot(x - px, y - py)
            active_temperature = state.get("temperature")
            if distance <= 0.30:
                if self.inside_since is None:
                    self.inside_since = t
                if type(active_temperature) in (int, float) and math.isfinite(active_temperature):
                    self.temperature = active_temperature
            else:
                self.inside_since = None
                self.temperature = None
            if distance <= 0.18:
                self.parking = True
            elif distance > 0.27:
                self.parking = False
            if self.parking and math.hypot(vx, vy) < 0.08:
                if self.still_since is None:
                    self.still_since = t
            else:
                self.still_since = None

            if (self.temperature is not None and self.inside_since is not None
                    and t - self.inside_since >= 0.30 and self.still_since is not None
                    and t - self.still_since >= 1.14):
                self.readings.append(self.temperature)
                log(f"Measured {tag} at {t:.2f}: {self.temperature} deg C; "
                    f"parked {t - self.still_since:.2f} s at ({x:.3f},{y:.3f})")
                if self.index + 1 == len(self.pumps):
                    return {"done": {"tag": self.pumps[0][0], "readings": self.readings}}
                self.index += 1
                self.phase = "retreat"
                self.inside_since = self.still_since = self.temperature = None
                self.parking = False
                return STOP
            if self.parking:
                return STOP
            goal_y = lane if x < 5.0 else ty
            fx = clamp(1.55*(tx-x) - 0.20*vx, 0.60)
            fy = clamp(1.65*(goal_y-y) - 0.20*vy, 0.36)

        c, s = math.cos(yaw), math.sin(yaw)
        return {"velocity": [c*fx + s*fy, -s*fx + c*fy, clamp(-2.0*yaw, 0.80)]}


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
