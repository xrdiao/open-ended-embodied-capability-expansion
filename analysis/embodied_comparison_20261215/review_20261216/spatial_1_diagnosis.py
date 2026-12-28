#!/usr/bin/env python3
"""Audit only the frozen peer-corrected Spatial initial-state-1 trace."""
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from evaluate import seed_process
from libero.libero.envs.predicates.base_predicates import On
from review import inspect_case, report_cells
from scene import Scene

GROUP = "peer-corrected"
CASE = ("libero_spatial", 0, 1)
BOWLS = ("akita_black_bowl_1", "akita_black_bowl_2")
PLATE = "plate_1"


def pose(state):
    values = state.get_geom_state()
    return {"xyz_m": values["pos"].tolist(), "quat_wxyz": values["quat"].tolist()}


def contact_geoms(sim, object_geoms):
    result = set()
    for index in range(sim.data.ncon):
        contact = sim.data.contact[index]
        first = sim.model.geom_id2name(contact.geom1)
        second = sim.model.geom_id2name(contact.geom2)
        if first in object_geoms:
            result.add(second)
        if second in object_geoms:
            result.add(first)
    return sorted(name for name in result if name is not None)


def snapshot(scene, robot_state, grip_command):
    env = scene.env.env
    states = env.object_states_dict
    plate = states[PLATE]
    plate_pose = pose(plate)
    plate_xyz = np.asarray(plate_pose["xyz_m"])
    gripper = env.robots[0].gripper
    left = gripper.important_geoms["left_finger"]
    right = gripper.important_geoms["right_finger"]
    objects = {}
    for name in BOWLS:
        bowl = states[name]
        model = env.get_object(name)
        bowl_pose = pose(bowl)
        xyz = np.asarray(bowl_pose["xyz_m"])
        relative = xyz - plate_xyz
        objects[name] = {
            **bowl_pose,
            "delta_from_plate_xyz_m": relative.tolist(),
            "plate_xy_distance_m": float(np.linalg.norm(relative[:2])),
            "plate_contact": bool(plate.check_contact(bowl)),
            "on_plate": bool(On()(bowl, plate)),
            "left_finger_contact": bool(env.check_contact(left, model)),
            "right_finger_contact": bool(env.check_contact(right, model)),
            "bilateral_grasp": bool(env._check_grasp(gripper, model)),
            "contact_geoms": contact_geoms(scene.sim, set(model.contact_geoms)),
        }
    return {
        "step": scene.steps,
        "success_predicate": bool(scene.success),
        "robot_state": robot_state.tolist(),
        "grip_command": grip_command,
        "plate": plate_pose,
        "bowls": objects,
    }


def main():
    row, events = inspect_case(GROUP, CASE, report_cells("REPORT.md"),
                               report_cells("REPORT_BASELINES.md"))
    controls = [event for event in events if event["event"] == "control"]
    if row["static_errors"] or len(controls) != 162:
        raise RuntimeError("Frozen input failed checks")
    seed_process(row["seed"])
    scene = Scene(*CASE, row["seed"])
    try:
        for key in ("init_file_state_sha256", "fixed_state_sha256", "start_state_sha256"):
            if getattr(scene, key) != row["start"][key]:
                raise RuntimeError(f"Initial hash mismatch: {key}")
        state = scene.state()
        if not np.array_equal(state, row["start"]["initial_robot_state"]):
            raise RuntimeError("Frozen initial robot state differs")
        if scene.success != row["initial_predicate"]:
            raise RuntimeError("Frozen initial predicate differs")
        history = [snapshot(scene, state, None)]
        for event in controls:
            scene.step(event["applied"])
            state = scene.state()
            if (scene.steps != event["step"] or scene.success != event["success_predicate"]
                    or not np.array_equal(state, event["state"])):
                raise RuntimeError(f"Frozen trace differs at step {event['step']}")
            history.append(snapshot(scene, state, event["applied"][6]))
        if any(frame["success_predicate"] != frame["bowls"][BOWLS[0]]["on_plate"]
               for frame in history):
            raise RuntimeError("Scene score and direct target On differ")
    finally:
        scene.close()

    run = {
        "method": GROUP,
        "case": row["case"],
        "seed": row["seed"],
        "trace_sha256": row["trace_sha256"],
        "start_hashes_equal": True,
        "robot_state_max_abs_error": 0,
        "scoring_replay_matches": True,
        "physical_steps": len(controls),
        "terminal_reason": row["terminal_reason"],
        "final_success": history[-1]["success_predicate"],
    }
    with (HERE / "spatial_1_diagnosis.jsonl").open("x") as stream:
        for record in (run, *history):
            print(json.dumps(record, allow_nan=False), file=stream)
    print(json.dumps(run, allow_nan=False))


if __name__ == "__main__":
    main()
