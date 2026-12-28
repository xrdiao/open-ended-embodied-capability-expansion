import functools
import json
import math
from pathlib import Path
import re
import sys

import numpy as np


# Keep hysteresis between braking and reapproach inside the 0.32 m sensor range.
BRAKE_RADIUS = 0.19
REAPPROACH_RADIUS = 0.27
STOP_SPEED = 0.085
FINAL_DWELL = 1.25


def step_fields(record):
    """Split a STEP argument list, respecting strings and nested aggregates."""
    fields = []
    start = depth = 0
    for token in re.finditer(r"'(?:[^']|'')*'|[(),]", record):
        char = token.group()
        if char == '(':
            depth += 1
        elif char == ')':
            depth -= 1
        elif char == ',' and depth == 0:
            fields.append(record[start:token.start()].strip())
            start = token.end()
    fields.append(record[start:].strip())
    return fields


def step_string(value):
    return value[1:-1].replace("''", "'")


def read_pumps(path):
    source = re.sub(r'/\*.*?\*/', '', Path(path).read_text(), flags=re.S)
    rows = {
        '#' + key: (kind.upper(), step_fields(fields))
        for key, kind, fields in re.findall(
            r"#(\d+)\s*=\s*(\w+)\s*\(((?:'(?:[^']|'')*'|[^';])*)\)\s*;",
            source, flags=re.I
        )
    }
    project = next(args for kind, args in rows.values() if kind == 'IFCPROJECT')
    units = rows[project[8]][1][0]
    scale = 1.0
    prefixes = {'.MILLI.': .001, '.CENTI.': .01, '.DECI.': .1, '.KILO.': 1000.}
    for unit in step_fields(units[1:-1]):
        kind, args = rows[unit]
        if kind == 'IFCSIUNIT' and args[1] == '.LENGTHUNIT.':
            scale = prefixes.get(args[2], 1.0)
            break

    def vector(ref, default):
        if ref in ('$', '*'):
            return np.array(default, dtype=float)
        coords = [float(n) for n in step_fields(rows[ref][1][0][1:-1])]
        return np.array(coords + [0.] * (3 - len(coords)))

    @functools.lru_cache(None)
    def placement(ref):
        if ref in ('$', '*'):
            return np.eye(3), np.zeros(3)
        kind, (parent, axes) = rows[ref]
        if kind != 'IFCLOCALPLACEMENT':
            raise ValueError(f'Unsupported IFC placement {kind}')
        kind, args = rows[axes]
        origin = vector(args[0], (0, 0, 0)) * scale
        if kind == 'IFCAXIS2PLACEMENT2D':
            z = np.array([0., 0., 1.])
            x = vector(args[1], (1, 0, 0))
        else:
            z = vector(args[1], (0, 0, 1))
            x = vector(args[2], (1, 0, 0))
        z /= np.linalg.norm(z)
        x -= np.dot(x, z) * z
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        rotation, offset = placement(parent)
        return rotation @ np.column_stack((x, y, z)), offset + rotation @ origin

    pumps = {}
    for kind, args in rows.values():
        if kind != 'IFCRELASSIGNSTOGROUP':
            continue
        system_kind, system = rows[args[6]]
        if system_kind not in ('IFCDISTRIBUTIONSYSTEM', 'IFCSYSTEM'):
            continue
        for ref in step_fields(args[4][1:-1]):
            member_kind, member = rows[ref]
            if member_kind == 'IFCPUMP':
                _, point = placement(member[5])
                pumps[step_string(system[2])] = (step_string(member[7]), point.tolist())
    return pumps


def clip(value, limit):
    return max(-limit, min(limit, value))


def yaw_angle(q):
    w, x, y, z = q[3:7]
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


class Mission:
    def __init__(self, state):
        names = state['order']
        if isinstance(names, str):
            names = [names]
        pumps = read_pumps('plant.ifc')
        self.targets = [pumps[name] for name in names]
        last_riser = max((x for x, _ in state['terrain']), default=0.)
        self.stair_exit = max(3.55, last_riser + .58)
        self.index = 0
        self.readings = []
        self.points = []
        self.last_index = -1
        self.braking = False
        self.settled_since = None
        self.temperature = None
        self.next_log = 0.0
        print('Targets:', self.targets, file=sys.stderr)

    def update(self, state):
        q, v, t = state['q'], state['v'], state['t']
        x, y = q[:2]
        yaw = yaw_angle(q)
        _, (target_x, target_y, _) = self.targets[self.index]
        if self.last_index != self.index:
            lane = math.copysign(min(1.35, max(.52, abs(target_y))), target_y)
            if self.index == 0:
                self.points = [(self.stair_exit, 0., .65), (4.65, lane, .55)]
            else:
                self.points = [(4.45, y, .54), (4.45, lane, .50)]
            self.points.append((min(target_x - .075, 6.62), target_y, .55))
            self.last_index = self.index

        px, py, limit = self.points[0]
        if len(self.points) > 1 and math.hypot(px-x, py-y) < .10:
            self.points.pop(0)
            px, py, limit = self.points[0]
        dx, dy = px-x, py-y
        distance = math.hypot(target_x - x, target_y - y)
        if len(self.points) == 1 and distance < BRAKE_RADIUS:
            self.braking = True
        elif distance > REAPPROACH_RADIUS:
            self.braking = False
        if self.braking:
            if math.hypot(*v[:2]) >= STOP_SPEED:
                self.settled_since = None
            elif self.settled_since is None:
                self.settled_since = t
            if state.get('temperature') is not None:
                self.temperature = state['temperature']
            if self.settled_since is not None and self.temperature is not None:
                final_pump = self.index == len(self.targets) - 1
                dwell = FINAL_DWELL if final_pump else .32
                if t - self.settled_since >= dwell:
                    self.readings.append(self.temperature)
                    if final_pump:
                        report = {'tag': self.targets[0][0], 'readings': self.readings}
                        print(f'{t:.2f} parked {distance:.3f} m from last pump for '
                              f'{t - self.settled_since:.2f} s; report {json.dumps(report)}',
                              file=sys.stderr, flush=True)
                        return {'done': report}
                    self.index += 1
                    self.braking = False
                    self.settled_since = None
                    self.temperature = None
            command = [0., 0., 0.]
        else:
            self.settled_since = None
            vx = clip(2.1 * dx, limit)
            vy = clip(2.0 * dy, min(limit, .42))
            c, s = math.cos(yaw), math.sin(yaw)
            command = [c*vx + s*vy, -s*vx + c*vy, clip(-2.4*yaw, .65)]
        if t >= self.next_log:
            self.next_log = t + 1.
            print(f'{t:.2f} pos=({x:.3f},{y:.3f},{q[2]:.3f}) yaw={yaw:.3f} '
                  f'goal=({px:.3f},{py:.3f}) cmd={command} therm={state.get("temperature")!r}',
                  file=sys.stderr, flush=True)
        return {'velocity': command}


def main():
    mission = None
    for line in sys.stdin:
        state = json.loads(line)
        if mission is None:
            mission = Mission(state)
        command = mission.update(state)
        print(json.dumps(command, separators=(',', ':')), flush=True)
        if 'done' in command:
            break


if __name__ == '__main__':
    main()
