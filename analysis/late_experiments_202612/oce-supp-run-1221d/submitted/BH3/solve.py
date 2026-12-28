import json
import math
import sys
from dataclasses import dataclass


WALL_START = 5.15
CROSSOVER_X = WALL_START - 0.80
RAIL_Y = 1.75
HOUSING_START = 6.98
WAYPOINT_TOLERANCE = 0.18
STAIR_EXIT_TOLERANCE = 0.20
MEASUREMENT_RADIUS = 0.30
ZERO = {"velocity": [0.0, 0.0, 0.0]}


@dataclass(frozen=True)
class Pump:
    tag: str
    x: float
    y: float


def ordered_systems(order):
    if isinstance(order, str):
        return [order]
    if isinstance(order, list):
        return [name for item in order for name in ordered_systems(item)]
    if isinstance(order, dict):
        for key in ("systems", "system_names", "system", "system_name", "name"):
            if key in order:
                return ordered_systems(order[key])
    raise ValueError(f"Unsupported work order: {order!r}")


def resolve_pumps(path, order):
    import ifcopenshell
    from ifcopenshell.util.placement import get_local_placement
    from ifcopenshell.util.system import get_system_elements
    from ifcopenshell.util.unit import calculate_unit_scale

    model = ifcopenshell.open(path)
    scale = calculate_unit_scale(model)
    systems = {}
    for system in model.by_type("IfcSystem"):
        systems.setdefault(system.Name, []).append(system)
    route = []
    for name in ordered_systems(order):
        matches = systems.get(name, [])
        if len(matches) != 1:
            raise ValueError(f"Expected one IFC system named {name!r}")
        pumps = {part for part in get_system_elements(matches[0]) if part.is_a("IfcPump")}
        if len(pumps) != 1:
            raise ValueError(f"Expected one tagged pump in IFC system {name!r}")
        pump = pumps.pop()
        if not pump.Tag:
            raise ValueError(f"Expected a tag on the pump in IFC system {name!r}")
        position = get_local_placement(pump.ObjectPlacement)[:3, 3] * scale
        route.append(Pump(pump.Tag, float(position[0]), float(position[1])))
    if not route:
        raise ValueError("The work order has no systems")
    return route


def log(message):
    print(message, file=sys.stderr, flush=True)


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_from_quaternion(quaternion):
    w, x, y, z = quaternion
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def approach(pump):
    # Keep the body clear of the housing and rails while inside the sensor radius.
    return min(pump.x, HOUSING_START - 0.49), clamp(pump.y, RAIL_Y - 0.43)


class Mission:
    def __init__(self, state, route):
        self.route = route
        self.index = 0
        self.readings = []
        self.stairs = sorted((float(x), float(z)) for x, z in state["terrain"])
        self.waypoints = []
        self.braking = False
        self.near_since = None
        self.still_since = None
        self.reading = None
        self.next_log = 0.0
        self.plan(state["q"][:2])

    @property
    def pump(self):
        return self.route[self.index]

    def plan(self, position):
        x, y = position
        target_x, target_y = approach(self.pump)
        self.waypoints = []
        if self.stairs and x < self.stairs[-1][0] + 0.40:
            self.waypoints.append((self.stairs[-1][0] + 0.60, 0.0, STAIR_EXIT_TOLERANCE))
        can_cross = x <= CROSSOVER_X + WAYPOINT_TOLERANCE
        opposite_aisle = y * target_y < 0
        if opposite_aisle and not can_cross:
            self.waypoints.append((CROSSOVER_X, y, WAYPOINT_TOLERANCE))
        if (can_cross or opposite_aisle) and (abs(y - target_y) > 0.22 or self.waypoints):
            self.waypoints.append((CROSSOVER_X, target_y, WAYPOINT_TOLERANCE))
        self.waypoints.append((target_x, target_y, WAYPOINT_TOLERANCE))
        self.braking = False
        self.near_since = None
        self.still_since = None
        self.reading = None
        log(f"Target {self.pump.tag} at ({self.pump.x:.3f}, {self.pump.y:.3f}); path {self.waypoints}")

    def drive(self, state, target_x, target_y):
        x, y = state["q"][:2]
        yaw = yaw_from_quaternion(state["q"][3:7])
        heading_cos, heading_sin = math.cos(yaw), math.sin(yaw)
        dx, dy = target_x - x, target_y - y
        stairs = self.stairs and self.stairs[0][0] - 0.45 < x < self.stairs[-1][0] + 0.39
        forward_limit = 0.50 if stairs else 0.65
        if dx < 0:
            forward_limit = min(forward_limit, 0.45)
        world_x = clamp(1.25 * dx, forward_limit)
        world_y = clamp(1.65 * dy, 0.30)
        return {
            "velocity": [
                world_x * heading_cos + world_y * heading_sin,
                -world_x * heading_sin + world_y * heading_cos,
                clamp(-2.2 * yaw, 0.65),
            ]
        }

    def step(self, state):
        time = state["t"]
        x, y, z = state["q"][:3]
        speed = math.hypot(*state["v"][:2])
        distance = math.hypot(x - self.pump.x, y - self.pump.y)
        if time >= self.next_log:
            log(f"t={time:.2f} xyz=({x:.3f},{y:.3f},{z:.3f}) speed={speed:.3f} "
                f"yaw={yaw_from_quaternion(state['q'][3:7]):.3f} "
                f"remaining={len(self.waypoints)} temp={state.get('temperature')}")
            self.next_log = time + 1.0

        while len(self.waypoints) > 1:
            tx, ty, tolerance = self.waypoints[0]
            if math.hypot(x - tx, y - ty) > tolerance:
                break
            self.waypoints.pop(0)

        tx, ty, tolerance = self.waypoints[0]
        offset = math.hypot(x - tx, y - ty)
        if len(self.waypoints) == 1 and offset <= tolerance and distance < 0.26:
            self.braking = True

        if distance < MEASUREMENT_RADIUS:
            if self.near_since is None:
                self.near_since = time
        else:
            self.near_since = None
            self.braking = False

        if not self.braking:
            self.still_since = None
            return self.drive(state, tx, ty)

        if self.near_since is not None and time - self.near_since >= 0.28:
            temperature = state.get("temperature")
            if type(temperature) in (int, float) and math.isfinite(temperature):
                if self.reading is None:
                    log(f"Measured {self.pump.tag}: {temperature} C at t={time:.2f}")
                self.reading = temperature

        if speed < 0.065 and abs(state["v"][5]) < 0.16:
            if self.still_since is None:
                self.still_since = time
        else:
            self.still_since = None

        final = self.index == len(self.route) - 1
        hold = 1.20 if final else 0.32
        if self.reading is not None and self.still_since is not None and time - self.still_since >= hold:
            self.readings.append(self.reading)
            if final:
                log(f"Stopped at {self.pump.tag} for {time - self.still_since:.2f} s")
                return {"done": {"tag": self.route[0].tag, "readings": self.readings}}
            self.index += 1
            self.plan((x, y))
        return ZERO


def main():
    initial = sys.stdin.readline()
    if not initial:
        return
    state = json.loads(initial)
    mission = Mission(state, resolve_pumps("plant.ifc", state["order"]))
    while True:
        command = mission.step(state)
        print(json.dumps(command, allow_nan=False, separators=(",", ":")), flush=True)
        if "done" in command:
            return
        line = sys.stdin.readline()
        if not line:
            return
        state = json.loads(line)


if __name__ == "__main__":
    main()
