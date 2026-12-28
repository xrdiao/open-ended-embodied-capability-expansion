#!/usr/bin/env python3
"""Collect private object evidence for two peer Object traces on the evaluator."""
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from evaluate import seed_process
from scene import Scene
from review import inspect_case, report_cells

GROUP = "peer-corrected"
SUITE = "libero_object"
TARGET = "alphabet_soup_1"
DISTRACTOR = "tomato_sauce_1"
BASKET = "basket_1"
REGION = "basket_1_contain_region"


def object_record(env, name):
    state = env.object_states_dict[name]
    geometry = state.get_geom_state()
    return {"world_xyz_m": geometry["pos"].tolist(), "world_quat_wxyz": geometry["quat"].tolist()}


def snapshot(scene):
    from libero.libero.envs.predicates.base_predicates import In

    env = scene.env.env
    states = env.object_states_dict
    region = states[REGION]
    site = env.object_sites_dict[REGION]
    center = env.sim.data.get_site_xpos(REGION)
    rotation = env.sim.data.get_site_xmat(REGION)
    extent = np.abs(rotation @ site.size)
    lower = center - extent
    lower[2] -= 0.01
    upper = center + extent
    basket = env.get_object(BASKET)
    result = {
        "step": scene.steps, "goal_success": scene.success,
        "basket": object_record(env, BASKET),
        "region": {
            "name": REGION, "world_center_xyz_m": center.tolist(),
            "world_rotation_matrix": rotation.tolist(), "local_size_m": list(site.size),
            "world_strict_lower_xyz_m": lower.tolist(),
            "world_strict_upper_xyz_m": upper.tolist(),
        },
        "objects": {},
    }
    gripper = env.robots[0].gripper
    for name in (TARGET, DISTRACTOR):
        state = states[name]
        obj = env.get_object(name)
        record = object_record(env, name)
        pos = np.array(record["world_xyz_m"])
        record.update(
            site_check_contact=bool(region.check_contact(state)),
            site_check_contain=bool(region.check_contain(state)),
            original_in=bool(In()(state, region)),
            actual_basket_geom_contact=bool(env.check_contact(basket, obj)),
            actual_gripper_contact=bool(env.check_contact(gripper, obj)),
            both_gripper_fingers_contact=bool(env._check_grasp(gripper, obj)),
            signed_margin_from_lower_xyz_m=(pos - lower).tolist(),
            signed_margin_from_upper_xyz_m=(upper - pos).tolist(),
        )
        result["objects"][name] = record
    return result


def audit(index):
    row, events = inspect_case(GROUP, (SUITE, 0, index), report_cells("REPORT.md"),
                               report_cells("REPORT_BASELINES.md"))
    seed_process(row["seed"])
    scene = Scene(SUITE, 0, index, row["seed"])
    try:
        history = [snapshot(scene)]
        mismatches = []
        state_max_abs = 0.0
        for event in events:
            if event["event"] != "control":
                continue
            scene.step(event["applied"])
            if (scene.steps, scene.success) != (event["step"], event["success_predicate"]):
                mismatches.append(event["step"])
            state_max_abs = max(state_max_abs, float(np.max(np.abs(scene.state() - event["state"]))))
            history.append(snapshot(scene))
        return {
            "case": row["case"], "method": GROUP, "recorded_reason": row["terminal_reason"],
            "trace_sha256": row["trace_sha256"], "seed": row["seed"],
            "warm_state_hash_equal": scene.start_state_sha256 == row["start"]["start_state_sha256"],
            "state_max_abs": state_max_abs, "predicate_or_step_mismatch": mismatches,
            "initial": history[0], "final": history[-1],
            "object_history": {
                name: {
                    "first_original_in_step": next(
                        (step["step"] for step in history if step["objects"][name]["original_in"]), None),
                    "original_in_steps": [step["step"] for step in history if step["objects"][name]["original_in"]],
                    "two_finger_contact_steps": [
                        step["step"] for step in history if step["objects"][name]["both_gripper_fingers_contact"]
                    ],
                    "peak_z_m": max(step["objects"][name]["world_xyz_m"][2] for step in history),
                }
                for name in (TARGET, DISTRACTOR)
            },
            "history": history,
        }
    finally:
        scene.close()


def main():
    with (HERE / "object_diagnosis.jsonl").open("x") as stream:
        for index in (0, 1):
            result = audit(index)
            print(json.dumps(result, allow_nan=False), file=stream, flush=True)
            print(json.dumps({key: value for key, value in result.items() if key != "history"}), flush=True)


if __name__ == "__main__":
    main()
