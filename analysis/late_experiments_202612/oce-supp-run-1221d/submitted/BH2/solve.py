"""IFC-guided thermal inspection for the simulated Go2."""

import json
import math
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / "extra"))
from plant_model import load_pumps


STOP = {"velocity": [0.0, 0.0, 0.0]}
MEASUREMENT_RADIUS = 0.32
PARK_MARGIN = 0.055


def log(message):
    print(message, file=sys.stderr, flush=True)


def system_names(order, known_names):
    if isinstance(order, str):
        name = order.strip()
        if name in known_names:
            return [name]
        names = [part.strip() for part in re.split(r"[,;，；\n]+|\s*(?:->|→)\s*", name)]
        if all(part in known_names for part in names):
            return names
        raise ValueError(f"Unknown pump system in order: {order!r}")
    if isinstance(order, list):
        return [name for entry in order for name in system_names(entry, known_names)]
    if isinstance(order, dict):
        for key in ("systems", "system", "system_names", "system_name"):
            if key in order:
                return system_names(order[key], known_names)
    raise ValueError(f"Unrecognized work order: {order!r}")


def limit(value, bound):
    return max(-bound, min(bound, value))


def yaw_of(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def walk(east, north, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return {"velocity": [
        limit(c * east + s * north, 1),
        limit(c * north - s * east, 1),
        limit(-2.2 * yaw, 0.65),
    ]}


class Inspection:
    def __init__(self, state):
        pumps = load_pumps("plant.ifc")
        self.targets = [pumps[name] for name in system_names(state["order"], pumps)]
        if not self.targets:
            raise ValueError("The work order does not list any pump systems")
        self.readings = []
        self.stage = "stairs" if state["terrain"] else "align"
        self.stair_exit = max((x for x, _ in state["terrain"]), default=0.0) + 0.48
        self.turnaround_x = max(4.35, min(4.58, self.stair_exit + 0.35))
        self.parked_at = None
        self.still_since = None
        self.temperature = None
        self.log_after = 0.0
        log(f"Targets: {self.targets}")

    def next_command(self, state):
        t = state["t"]
        q = state["q"]
        x, y, z = q[:3]
        vx, vy, vz, wx, wy, wz = state["v"][:6]
        yaw = yaw_of(q)
        tag, (pump_x, pump_y, _) = self.targets[len(self.readings)]
        park_x = min(6.55, pump_x - 0.045)
        park_y = math.copysign(max(0.42, min(1.39, abs(pump_y))), pump_y)
        distance = math.hypot(x - pump_x, y - pump_y)
        position_error = math.hypot(x - park_x, y - park_y)

        if t >= self.log_after:
            self.log_after = t + 0.75
            log(f"{t:5.2f} {self.stage:8} xyz={x:.3f},{y:.3f},{z:.3f} "
                f"yaw={yaw:.3f} v={vx:.2f},{vy:.2f} temp={state.get('temperature')!r}")

        if self.stage == "stairs":
            if x < self.stair_exit:
                return walk(0.70, limit(-1.4*y, 0.25), yaw)
            self.stage = "align"

        if self.stage == "retreat":
            if x > self.turnaround_x + 0.11:
                return walk(limit(1.55*(self.turnaround_x - x), 0.55),
                            limit(1.8*(self.departure_y - y), 0.27), yaw)
            self.stage = "align"

        if self.stage == "align":
            if abs(x - self.turnaround_x) > 0.20 or abs(y - park_y) > 0.13:
                return walk(limit(1.6*(self.turnaround_x - x), 0.48),
                            limit(1.7*(park_y - y), 0.43), yaw)
            self.stage = "approach"

        if self.stage == "approach":
            if position_error > 0.10 or distance > MEASUREMENT_RADIUS - PARK_MARGIN:
                return walk(limit(1.65*(park_x - x), 0.53),
                            limit(1.9*(park_y - y), 0.28), yaw)
            self.stage = "park"
            self.parked_at = t

        if distance > MEASUREMENT_RADIUS - 0.025:
            self.stage = "approach"
            self.still_since = None
            self.temperature = None
            return walk(limit(1.65*(park_x - x), 0.35),
                        limit(1.9*(park_y - y), 0.28), yaw)

        reading = state.get("temperature")
        if isinstance(reading, (int, float)) and not isinstance(reading, bool):
            if math.isfinite(reading) and distance < MEASUREMENT_RADIUS:
                self.temperature = reading

        if math.hypot(vx, vy, vz) > 0.035 or math.hypot(wx, wy, wz) > 0.20:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = t

        final = len(self.readings) + 1 == len(self.targets)
        parked = self.still_since is not None and t - self.still_since >= 1.15
        if self.temperature is not None and (parked if final else t - self.parked_at >= 0.35):
            self.readings.append(self.temperature)
            log(f"{t:.2f}s {tag} {self.temperature} C at ({x:.3f}, {y:.3f}), "
                f"{distance:.3f} m from the pump's inspection point")
            if final:
                return {"done": {"tag": self.targets[0][0], "readings": self.readings}}
            self.departure_y = park_y
            self.stage = "retreat"
            self.still_since = None
            self.temperature = None
        return STOP


def main():
    inspection = None
    for line in sys.stdin:
        state = json.loads(line)
        if inspection is None:
            inspection = Inspection(state)
        command = inspection.next_command(state)
        print(json.dumps(command, separators=(",", ":"), allow_nan=False), flush=True)
        if "done" in command:
            break


if __name__ == "__main__":
    main()
