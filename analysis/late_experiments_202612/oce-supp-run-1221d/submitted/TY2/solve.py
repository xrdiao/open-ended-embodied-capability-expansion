"""Read the IFC work order, navigate to its pumps, and report sensor readings."""

from collections import defaultdict
import json
import math
from pathlib import Path
import re
import sys

import numpy as np


STEP_ENTITY = re.compile(
    r"#(\d+)\s*=\s*([A-Z0-9_]+)\s*\(((?:'[^']*(?:''[^']*)*'|[^';])*)\)\s*;",
    re.I,
)
STEP_TOKEN = re.compile(r"'(?:[^']|'')*'|#[0-9]+|[^\s(),'\x22]+|[(),]")
STEP_UNICODE = re.compile(r"\\X([24])\\([0-9A-Fa-f]+)\\X0\\")
SI_PREFIX = {
    "EXA": 1e18, "PETA": 1e15, "TERA": 1e12, "GIGA": 1e9, "MEGA": 1e6,
    "KILO": 1e3, "HECTO": 1e2, "DECA": 1e1, "DECI": 1e-1, "CENTI": 1e-2,
    "MILLI": 1e-3, "MICRO": 1e-6, "NANO": 1e-9, "PICO": 1e-12,
    "FEMTO": 1e-15, "ATTO": 1e-18,
}
WALL_START_X = 5.15
WALL_HALF_WIDTH = 0.10
RAIL_Y = 1.75
EQUIPMENT_START_X = 6.98
INSPECTION_RADIUS = 0.32
RECHECK_TEMPERATURE = 70.0
STOP_TIME = 1.10


def decode_step_string(token):
    def decode_unicode(match):
        encoding = "utf-16-be" if match[1] == "2" else "utf-32-be"
        return bytes.fromhex(match[2]).decode(encoding)

    return STEP_UNICODE.sub(decode_unicode, token[1:-1].replace("''", "'"))


def step_arguments(source):
    stack = [[]]
    for token in STEP_TOKEN.findall(source):
        if token == "(":
            values = []
            stack[-1].append(values)
            stack.append(values)
        elif token == ")":
            stack.pop()
        elif token.startswith("'"):
            stack[-1].append(decode_step_string(token))
        elif token.startswith("#"):
            stack[-1].append(int(token[1:]))
        elif token in ("$", "*"):
            stack[-1].append(None)
        elif token != ",":
            try:
                value = float(token)
            except ValueError:
                value = token
            stack[-1].append(value)
    return stack[0]


def read_pumps(path):
    # IFC group assignment and placement conventions follow the IFC schema and
    # the placement composition described by IfcOpenShell.
    entities = {
        int(number): (kind.upper(), step_arguments(args))
        for number, kind, args in STEP_ENTITY.findall(path.read_text(encoding="utf-8"))
    }
    scale = 1.0
    for kind, args in entities.values():
        if kind == "IFCSIUNIT" and args[1] == ".LENGTHUNIT." and args[3] == ".METRE.":
            scale = SI_PREFIX[args[2].strip(".")] if args[2] else 1.0
            break

    def vector(ref, default):
        return np.array(default if ref is None else entities[ref][1][0], dtype=float)

    def placement(ref):
        if ref is None:
            return np.eye(4)
        parent, axes = entities[ref][1]
        kind, args = entities[axes]
        transform = np.eye(4)
        if kind == "IFCAXIS2PLACEMENT2D":
            x = vector(args[1], (1, 0))
            x /= np.linalg.norm(x)
            transform[:2, 0] = x
            transform[:2, 1] = (-x[1], x[0])
            transform[:2, 3] = vector(args[0], (0, 0))
        else:
            z = vector(args[1], (0, 0, 1))
            z /= np.linalg.norm(z)
            default_x = (1, 0, 0) if abs(z[0]) < 0.99 else (0, 1, 0)
            x = vector(args[2], default_x)
            x -= z * np.dot(x, z)
            x /= np.linalg.norm(x)
            transform[:3, :3] = np.column_stack((x, np.cross(z, x), z))
            transform[:3, 3] = vector(args[0], (0, 0, 0))
        return placement(parent) @ transform

    systems = defaultdict(set)
    for kind, args in entities.values():
        if kind not in ("IFCRELASSIGNSTOGROUP", "IFCRELASSIGNSTOGROUPBYFACTOR"):
            continue
        group = args[6]
        if entities[group][0] not in ("IFCDISTRIBUTIONSYSTEM", "IFCDISTRIBUTIONCIRCUIT", "IFCSYSTEM"):
            continue
        systems[group].update(args[4])

    pumps_by_valve = {}
    pumps = []
    for members in systems.values():
        valves = [entities[ref][1][7] for ref in members if entities[ref][0] == "IFCVALVE"]
        equipment = [entities[ref][1] for ref in members if entities[ref][0] == "IFCPUMP"]
        if len(equipment) == 1:
            pump = equipment[0]
            world = placement(pump[5])[:3, 3] * scale
            target = (pump[7], *world.tolist())
            pumps.append(target)
            for valve in valves:
                pumps_by_valve[valve] = target
    return pumps_by_valve, pumps


def clip(value, low, high):
    return min(high, max(low, value))


def yaw_of(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def drive(state, vx, vy, heading=0.0):
    yaw = yaw_of(state["q"])
    c, s = math.cos(yaw), math.sin(yaw)
    error = math.remainder(heading - yaw, 2 * math.pi)
    return {"velocity": [
        clip(c*vx + s*vy, -1, 1),
        clip(-s*vx + c*vy, -1, 1),
        clip(2.0*error, -0.65, 0.65),
    ]}


def temperature_value(value, tag):
    if isinstance(value, (float, int)) and not isinstance(value, bool):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        if "tag" in value and value["tag"] != tag:
            return None
        for key in (tag, "value", "celsius", "temperature"):
            if key in value:
                reading = temperature_value(value[key], tag)
                if reading is not None:
                    return reading
    return None


class Mission:
    def __init__(self, first):
        valves = first["order"]
        if isinstance(valves, dict):
            valves = valves["valves"] if "valves" in valves else valves["valve"]
        if isinstance(valves, str):
            valves = [valves]
        pumps_by_valve, pumps = read_pumps(Path("plant.ifc"))
        self.target = pumps_by_valve[valves[0]]
        self.first_tag = self.target[0]
        alternatives = [pump for pump in pumps if pump[0] != self.first_tag]
        self.recheck = min(
            alternatives,
            key=lambda pump: math.hypot(pump[1] - self.target[1], pump[2] - self.target[2]),
            default=None,
        )
        self.terrain = sorted(first["terrain"])
        self.readings = []
        self.stop_start = None
        self.sample = None
        self.log_time = -1
        self.across_x = WALL_START_X - 0.80
        self.stage = "stairs" if first["q"][0] < self.across_x else "align"
        self.progress_x = first["q"][0]
        self.progress_time = first["t"]
        print(f"Work order {valves!r}, first pump {self.target!r}", file=sys.stderr)

    def stair_speed(self, x, t):
        if x > self.progress_x + 0.045:
            self.progress_x = x
            self.progress_time = t
        if self.terrain and self.terrain[0][0] - 0.45 < x < self.terrain[-1][0] + 0.35:
            # Vary the commanded stride only if forward progress stalls at a riser.
            stalled = t - self.progress_time - 1.4
            if stalled > 0:
                return (0.53, 0.77, 0.65)[int(stalled / 1.4) % 3]
        return 0.65

    def tick(self, state):
        tag, pump_x, pump_y, _ = self.target
        x, y, z = state["q"][:3]
        t = state["t"]
        lane_y = math.copysign(clip(abs(pump_y), WALL_HALF_WIDTH + 0.37, RAIL_Y - 0.44),
                               pump_y)
        stop_x = min(pump_x, EQUIPMENT_START_X - 0.43)
        dist = math.hypot(x - pump_x, y - pump_y)
        offset = math.hypot(stop_x - pump_x, lane_y - pump_y)
        stop_radius = clip(offset + 0.05, 0.20, INSPECTION_RADIUS - 0.05)
        speed = math.hypot(*state["v"][:3])
        if t >= self.log_time + 1.0:
            self.log_time = t
            print(f"{t:6.2f} {self.stage:7} pos {x:6.3f} {y:6.3f} {z:6.3f} "
                  f"speed {speed:.2f} yaw {yaw_of(state['q']):.2f} "
                  f"temp {state.get('temperature')!r}", file=sys.stderr)

        if self.stage == "stairs":
            if x < self.across_x - 0.10:
                return drive(state, self.stair_speed(x, t), clip(-1.7*y, -0.35, 0.35))
            self.stage = "align"

        if self.stage == "return":
            if x > self.across_x + 0.12:
                return drive(state, clip(1.6*(self.across_x - x), -0.52, 0), 0)
            self.stage = "align"

        if self.stage == "align":
            if abs(y - lane_y) > 0.09:
                return drive(state, clip(2*(self.across_x - x), -0.32, 0.32),
                             clip(1.8*(lane_y - y), -0.52, 0.52))
            self.stage = "approach"

        if self.stage == "approach":
            if dist > stop_radius:
                return drive(state, clip(1.45*(stop_x - x), -0.25, 0.62),
                             clip(2*(lane_y - y), -0.35, 0.35))
            self.stage = "stop"

        if dist > INSPECTION_RADIUS - 0.02:
            self.stop_start = None
            self.sample = None
            self.stage = "approach"
            return drive(state, clip(1.3*(stop_x - x), -0.24, 0.24),
                         clip(1.8*(lane_y - y), -0.25, 0.25))

        reading = temperature_value(state.get("temperature"), tag)
        if reading is not None:
            if self.sample is None:
                print(f"Measured {tag}: {reading} C at {t:.2f} s", file=sys.stderr)
            self.sample = reading
        if speed > 0.065 or math.hypot(*state["v"][3:6]) > 0.22:
            self.stop_start = None
        elif self.stop_start is None:
            self.stop_start = t
        elif self.sample is not None and t - self.stop_start >= STOP_TIME:
            print(f"Stopped by {tag} for {t - self.stop_start:.2f} s "
                  f"at {dist:.3f} m from its inspection point", file=sys.stderr)
            self.readings.append(self.sample)
            if len(self.readings) == 2 or self.sample < RECHECK_TEMPERATURE or self.recheck is None:
                report = {"tag": self.first_tag, "readings": self.readings}
                print(f"Report {json.dumps(report)}", file=sys.stderr)
                return {"done": report}
            self.target = self.recheck
            print(f"Rechecking at {self.target[0]} after {self.sample} C", file=sys.stderr)
            self.stop_start = None
            self.sample = None
            self.stage = "return"
        return {"velocity": [0.0, 0.0, 0.0]}


def main():
    mission = None
    for line in sys.stdin:
        state = json.loads(line)
        if mission is None:
            mission = Mission(state)
        command = mission.tick(state)
        print(json.dumps(command, separators=(",", ":")), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
