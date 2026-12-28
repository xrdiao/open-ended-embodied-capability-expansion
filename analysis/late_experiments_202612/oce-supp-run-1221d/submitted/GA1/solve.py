import json
import os
from pathlib import Path
import sys


os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
local_extra = Path(__file__).resolve().with_name("extra")
if local_extra.is_dir():
    sys.path.insert(0, str(local_extra))

import numpy as np

from stair_plant import Plant
from stair_policy import DEFAULT_SPEED, JOINT_NAMES, Route, StairPolicy
from stair_routes import RoutePlanner, steady_in_goal


def read_state(frame, joint_order):
    q = np.asarray(frame["q"], dtype=np.float64)
    v = np.asarray(frame["v"], dtype=np.float64)
    return {"t": frame["t"],
            "q": np.concatenate((q[:7], q[7:][joint_order])),
            "v": np.concatenate((v[:6], v[6:][joint_order]))}


def send(message):
    print(json.dumps(message, separators=(",", ":")), flush=True)


def main():
    first = sys.stdin.readline()
    if not first:
        return
    frame = json.loads(first)
    joint_order = np.array([frame["joints"].index(name) for name in JOINT_NAMES])
    output_order = np.argsort(joint_order)
    state = read_state(frame, joint_order)
    state["bounds"] = np.asarray(frame["bounds"])[joint_order]
    state["terrain"] = frame["terrain"]
    top_x, top_z = state["terrain"][-1]

    route = Route(DEFAULT_SPEED, max(3.50, top_x + 0.65))
    policy = StairPolicy(state, route)
    planner = RoutePlanner(state, route, policy.session, policy.plant)
    route_announced = False
    stable_since = None
    next_log = 0.0

    while True:
        q, v, t = state["q"], state["v"], state["t"]
        if planner.selected is None:
            planner.advance(t, budget=240)
        if not route_announced and planner.selected is not None:
            policy.route = planner.selected
            print(f"route speed={policy.route.speed:.2f} stop_x={policy.route.stop_x:.2f} "
                  f"preview_shift={policy.route.preview_shift:.3f} "
                  f"approach_time={policy.route.approach_time:.2f} previews={planner.attempts}",
                  file=sys.stderr)
            route_announced = True

        steady = (steady_in_goal(q, v, top_z)
                  and planner.shadow.support_at(state) == Plant.BOTH_ON_TOP)
        if steady:
            if stable_since is None:
                stable_since = t
        else:
            stable_since = None
        stable_time = 0.0 if stable_since is None else t - stable_since
        if t >= next_log:
            x, y, z = q[:3]
            print(f"t={t:.2f} x={x:.3f} y={y:.3f} z={z:.3f} stable={stable_time:.2f}", file=sys.stderr)
            next_log += 0.5
        if stable_time >= 1.24 or t >= 24.0:
            send({"done": {"success": stable_time >= 1.24, "position": q[:3].tolist(),
                           "stable_seconds": round(stable_time, 2), "both_feet": bool(steady)}})
            return

        torque = policy.torque(state)
        send({"torque": torque[output_order].tolist()})
        line = sys.stdin.readline()
        if not line:
            return
        state = read_state(json.loads(line), joint_order)


if __name__ == "__main__":
    main()
