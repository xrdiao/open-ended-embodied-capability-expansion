import json
import math
import sys
from dataclasses import dataclass

import ifcopenshell
from ifcopenshell.util.placement import get_local_placement
from ifcopenshell.util.unit import calculate_unit_scale


@dataclass(frozen=True)
class Pump:
    tag: str
    x: float
    y: float


def find_pumps(valve_tag):
    model = ifcopenshell.open("plant.ifc")
    valve, = (v for v in model.by_type("IfcValve") if v.Tag == valve_tag)
    systems = {
        rel.RelatingGroup
        for rel in valve.HasAssignments
        if rel.is_a("IfcRelAssignsToGroup") and rel.RelatingGroup.is_a("IfcSystem")
    }
    primary, = {
        member
        for system in systems
        for rel in system.IsGroupedBy
        for member in rel.RelatedObjects
        if member.is_a("IfcPump")
    }
    secondary, = (pump for pump in model.by_type("IfcPump") if pump != primary)
    scale = calculate_unit_scale(model)
    pumps = []
    for pump in (primary, secondary):
        x, y = get_local_placement(pump.ObjectPlacement)[:2, 3] * scale
        pumps.append(Pump(pump.Tag, float(x), float(y)))
    return pumps


STOP = {"velocity": [0.0, 0.0, 0.0]}
# The common landing is past the stairs and before the divider begins at x=5.15.
CROSS_X = 4.48
FARTHEST_STOP_X = 6.52
SENSOR_RADIUS = 0.32
PARKING_TOLERANCE = 0.12
RECHECK_THRESHOLD = 70.0


def log(message):
    print(message, file=sys.stderr, flush=True)


def clamp(value, maximum):
    return max(-maximum, min(maximum, value))


def heading(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def drive(state, target_x, target_y, max_x, max_y):
    x, y = state["q"][:2]
    yaw = heading(state["q"])
    dx, dy = target_x - x, target_y - y
    vx = clamp(2.0 * dx, max_x)
    vy = clamp(2.0 * dy, max_y)
    c, s = math.cos(yaw), math.sin(yaw)
    return {
        "velocity": [
            clamp(c * vx + s * vy, 1.0),
            clamp(-s * vx + c * vy, 1.0),
            clamp(-2.5 * yaw, 0.8),
        ]
    }


class Mission:
    def __init__(self, initial):
        self.pumps = find_pumps(initial["order"])
        self.index = 0
        self.phase = "climb"
        self.readings = []
        self.still_since = None
        self.next_log = 0.0
        log(f"Work order {initial['order']}, pumps {self.pumps}")

    def step(self, state):
        x, y, z = state["q"][:3]
        now = state["t"]
        if now >= self.next_log:
            log(f"{now:.2f} {self.phase} xyz=({x:.3f}, {y:.3f}, {z:.3f}) "
                f"yaw={heading(state['q']):.3f} temp={state.get('temperature')!r}")
            self.next_log = now + 2.0

        target = self.pumps[self.index]
        stop_x = min(target.x, FARTHEST_STOP_X)
        if self.phase == "climb":
            if x < CROSS_X - 0.08:
                return drive(state, CROSS_X, 0.0, 0.76, 0.35)
            self.phase = "align"
        if self.phase == "retreat":
            if x > CROSS_X + 0.08:
                return drive(state, CROSS_X, self.pumps[0].y, 0.55, 0.35)
            self.phase = "align"
        if self.phase == "align":
            if abs(y - target.y) > 0.10:
                return drive(state, CROSS_X, target.y, 0.3, 0.48)
            self.phase = "approach"
        if self.phase == "approach":
            if math.hypot(stop_x - x, target.y - y) > PARKING_TOLERANCE:
                return drive(state, stop_x, target.y, 0.62, 0.34)
            self.still_since = None
            self.phase = "measure"

        distance = math.hypot(target.x - x, target.y - y)
        speed = math.hypot(*state["v"][:2])
        if distance > SENSOR_RADIUS - 0.015:
            self.phase = "approach"
            self.still_since = None
            return drive(state, stop_x, target.y, 0.25, 0.25)
        if speed > 0.09 or abs(state["v"][5]) > 0.12:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now

        temperature = state.get("temperature")
        if len(self.readings) == self.index and isinstance(temperature, (int, float)):
            self.readings.append(temperature)
            log(f"{now:.2f} measured {target.tag} at {temperature} C")
            if self.index == 0 and temperature >= RECHECK_THRESHOLD:
                self.index = 1
                self.phase = "retreat"
                self.still_since = None
                return STOP
        if len(self.readings) > self.index and self.still_since is not None:
            if now - self.still_since >= 1.05:
                log(f"{now:.2f} parked at {target.tag}")
                return {"done": {"tag": self.pumps[0].tag, "readings": self.readings}}
        return STOP


def main():
    mission = None
    for line in sys.stdin:
        state = json.loads(line)
        if mission is None:
            mission = Mission(state)
        command = mission.step(state)
        print(json.dumps(command, allow_nan=False), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
