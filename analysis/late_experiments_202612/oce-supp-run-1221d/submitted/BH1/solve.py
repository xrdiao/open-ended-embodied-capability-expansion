import json
import math
import re
import sys
from dataclasses import dataclass


def log(message):
    print(message, file=sys.stderr, flush=True)


@dataclass(frozen=True)
class Pump:
    tag: str
    x: float
    y: float


def ordered_systems(order, names):
    if isinstance(order, dict):
        order = next(order[k] for k in ("systems", "system_names", "system", "system_name") if k in order)
    if isinstance(order, str):
        order = order.strip()
        if order in names:
            return [order]
        order = re.split(r"\s*(?:,|;|\n|->)\s*", order)
    if not order or any(name not in names for name in order):
        raise ValueError(f"Unknown IFC system in order {order!r}")
    return order


def load_pumps(path, order):
    import ifcopenshell
    from ifcopenshell.util.placement import get_local_placement
    from ifcopenshell.util.unit import calculate_unit_scale

    model = ifcopenshell.open(path)
    systems = {system.Name: system for system in model.by_type("IfcDistributionSystem")}
    unit_scale = calculate_unit_scale(model)
    pumps = []
    for name in ordered_systems(order, systems):
        system = systems[name]
        members = {
            member for assignment in system.IsGroupedBy
            for member in assignment.RelatedObjects if member.is_a("IfcPump")
        }
        pump, = members
        xyz = get_local_placement(pump.ObjectPlacement)[:3, 3] * unit_scale
        pumps.append(Pump(pump.Tag, float(xyz[0]), float(xyz[1])))
        log(f"{name}: {pump.Tag} at ({xyz[0]:.3f}, {xyz[1]:.3f}) m")
    return pumps


def clamp(value, low, high):
    return min(high, max(low, value))


def heading(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def command(q, vx, vy):
    yaw = heading(q)
    c, s = math.cos(yaw), math.sin(yaw)
    return [vx*c + vy*s, -vx*s + vy*c, clamp(-2.0*yaw, -0.60, 0.60)]


def track(q, target, forward_limit, lateral_limit):
    return command(q, clamp(1.65*(target[0] - q[0]), -forward_limit, forward_limit),
                   clamp(2.0*(target[1] - q[1]), -lateral_limit, lateral_limit))


def temperature(state, tag):
    sample = state.get("temperature")
    if isinstance(sample, dict):
        sample = sample.get(tag, sample.get("value"))
    if type(sample) in (float, int) and math.isfinite(sample):
        return sample
    return None


class Mission:
    # The full robot can change lanes here, before reaching the divider.
    CROSSOVER_X = 4.22
    STAIR_SPEED = 0.65

    def __init__(self, initial):
        self.pumps = load_pumps("plant.ifc", initial["order"])
        self.readings = []
        terrain = initial["terrain"]
        self.top_x = terrain[-1][0] if terrain else 0
        self.mode = "stairs"
        self.hold_since = None
        self.sample = None
        self.last_log = -1.0

    def step(self, state):
        t = state["t"]
        q = state["q"]
        x, y = q[:2]
        pump = self.pumps[len(self.readings)]
        lane_y = clamp(abs(pump.y), 0.63, 1.22) * (1 if pump.y >= 0 else -1)
        # Leave room for the front legs while keeping the temperature sensor in range.
        park = (min(pump.x - 0.09, 6.40), lane_y)

        if t - self.last_log >= 1.0:
            self.last_log = t
            log(f"t={t:.2f} {self.mode} xyz=({x:.3f},{y:.3f},{q[2]:.3f}) yaw={heading(q):.2f}")

        if self.mode == "stairs":
            if x >= self.top_x + 0.53:
                self.mode = "align"
            else:
                return {"velocity": command(q, self.STAIR_SPEED, clamp(-2*y, -0.28, 0.28))}

        if self.mode == "retreat":
            if x <= self.CROSSOVER_X + 0.09:
                self.mode = "align"
            else:
                return {"velocity": track(q, (self.CROSSOVER_X, self.departure_y), 0.55, 0.26)}

        if self.mode == "align":
            if abs(x - self.CROSSOVER_X) < 0.1 and abs(y - lane_y) < 0.085:
                self.mode = "approach"
            else:
                return {"velocity": track(q, (self.CROSSOVER_X, lane_y), 0.55, 0.42)}

        distance = math.hypot(x - pump.x, y - pump.y)
        if self.mode == "approach":
            if math.hypot(x - park[0], y - park[1]) > 0.055 or abs(heading(q)) > 0.10:
                return {"velocity": track(q, park, 0.58, 0.34)}
            self.mode = "hold"
            self.hold_since = None
            self.sample = None

        if distance > 0.29:
            self.mode = "approach"
            return {"velocity": track(q, park, 0.25, 0.23)}

        reading = temperature(state, pump.tag)
        if reading is not None and self.sample is None:
            self.sample = reading
            log(f"t={t:.2f} {pump.tag} = {reading} C; distance={distance:.3f} m")

        if math.hypot(*state["v"][:2]) <= 0.12 and abs(state["v"][5]) <= 0.25:
            if self.hold_since is None:
                self.hold_since = t
        else:
            self.hold_since = None

        if self.sample is not None and self.hold_since is not None:
            dwell = 1.15 if len(self.readings) == len(self.pumps) - 1 else 0.34
            if t - self.hold_since >= dwell:
                self.readings.append(self.sample)
                if len(self.readings) == len(self.pumps):
                    log(f"t={t:.2f} parked at {pump.tag}; distance={distance:.3f} m")
                    return {"done": {"tag": self.pumps[0].tag, "readings": self.readings}}
                self.departure_y = lane_y
                self.mode = "retreat"
        return {"velocity": [0, 0, 0]}


def main():
    mission = None
    for line in sys.stdin:
        state = json.loads(line)
        if mission is None:
            mission = Mission(state)
        out = mission.step(state)
        print(json.dumps(out, separators=(",", ":")), flush=True)
        if "done" in out:
            break


if __name__ == "__main__":
    main()
