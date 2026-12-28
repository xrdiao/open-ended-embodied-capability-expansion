#!/usr/bin/env python3
"""Audit the 12 frozen result directories, then replay only recorded controls."""
import argparse
import hashlib
from importlib import metadata
import json
from pathlib import Path
import re
import sys
import traceback

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

import numpy as np

GROUPS = ("vla", "rua", "peer-corrected")
HASHES = ("init_file_state_sha256", "fixed_state_sha256", "start_state_sha256")
START_KEYS = (*HASHES, "seed", "language", "initial_robot_state", "physics", "physical_budget")
EXPECTED_PHYSICS = {
    "control_hz": 20, "mujoco_timestep_s": 0.002, "controller": "OSC_POSE", "warmup_steps": 10,
}


def sha_file(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def vector(value, size):
    if not isinstance(value, list) or len(value) != size:
        raise ValueError(f"Expected {size} components: {value!r}")
    if any(type(item) not in (int, float) for item in value):
        raise ValueError(f"Expected numeric components: {value!r}")
    array = np.array(value, dtype=np.float64)
    if not np.isfinite(array).all():
        raise ValueError(f"Nonfinite vector: {value!r}")
    return array


def report_cells(name):
    pattern = re.compile(
        r"\[(成功|未成功|失败)\]\(results/([^/]+)/([^/]+)/result\.json\)"
        r"[^|]*?(\d+)\s*步\s*/\s*(\d+)\s*(?:次|决策)"
        r"[^|]*?(\d+\.\d+)\s*(?:秒|s)"
    )
    source = (ROOT / name).read_text()
    return {
        (method, case): {
            "success": status == "成功", "steps": int(steps),
            "decisions": int(decisions), "wall_seconds_display": wall,
            "cell": line[match.start():line.index("|", match.end())].strip(),
        }
        for line in source.splitlines()
        for match in pattern.finditer(line)
        for status, method, case, steps, decisions, wall in [match.groups()]
    }


def inspect_case(group, case, report, baseline):
    suite, task, init = case
    label = f"{suite}-{task}-{init}"
    directory = ROOT / "results" / group / label
    trace = directory / "trace.jsonl"
    result_path = directory / "result.json"
    result = json.loads(result_path.read_text())
    events = [json.loads(line) for line in trace.read_text().splitlines()]
    initial = events[0]
    controls = [event for event in events if event["event"] == "control"]
    decisions = [event for event in events if event["event"] == "decision"]
    first = next((event["step"] for event in [dict(initial, step=0), *controls]
                  if event["success_predicate"] is True), None)
    errors = []

    def check(condition, label):
        if not condition:
            errors.append(label)

    check(initial["event"] == "initial" and events[-1]["event"] == "result", "trace endpoints")
    check(all(event["event"] in ("decision", "control") for event in events[1:-1]),
          "unexpected trace event")
    check({k: v for k, v in events[-1].items() if k not in ("event", "t_s")} == result,
          "trace result and result.json differ")
    check([event["step"] for event in controls] == list(range(1, len(controls) + 1)),
          "noncontiguous step numbers")
    check([event["turn"] for event in decisions] == list(range(len(decisions))),
          "noncontiguous decision turns")
    check((result["suite"], result["task"], result["init_index"]) == case, "result case")
    check(result["method"] == ("peer" if group == "peer-corrected" else group), "method")
    check(result["planned"] and not result["smoke"] and result["status"] == "complete",
          "formal completion")
    check(all(initial[key] == result[key] for key in (*START_KEYS, "initial_images")),
          "initial and result metadata")
    check(result["seed"] == 20261215 + task * 100 + init, "seed")
    check(result["physics"] == EXPECTED_PHYSICS, "physics metadata")
    budget = {"libero_spatial": 220, "libero_object": 280}[suite]
    check(result["physical_budget"] == budget and len(controls) <= budget, "physical budget")
    check(len(controls) == result["physical_steps"], "control event count")
    check(len(decisions) == result["decisions"], "decision event count")
    check(type(result["success"]) is bool and result["success"] == (first is not None),
          "recorded predicate and result.json disagree")
    check(first is None or first == len(controls), "trace continues after first true")
    reason = result["terminal_reason"]
    check((reason == "success") == result["success"], "success and stop reason disagree")
    if reason == "physical_budget":
        check(len(controls) == budget, "premature physical budget stop")
    if reason == "decision_budget":
        check(len(decisions) == result["decision_budget"], "premature decision budget stop")
    if reason == "solver_done":
        check(bool(decisions) and decisions[-1]["end"] == reason and not decisions[-1]["proposed"],
              "solver_done event differs")
    for key, cells in [("REPORT.md", report), ("REPORT_BASELINES.md", baseline)]:
        if key == "REPORT_BASELINES.md" and group == "peer-corrected":
            continue
        cell = cells.get((group, label))
        check(bool(cell) and (cell["success"], cell["steps"], cell["decisions"],
                              cell["wall_seconds_display"]) ==
              (result["success"], len(controls), len(decisions), f'{result["wall_seconds"]:.1f}'),
              f"{key} score/steps/decisions/wall time differ")
    reason_text = {
        "success": ("谓词判真", "官方谓词判真"),
        "physical_budget": ("物理步用尽", "物理预算耗尽"),
        "decision_budget": ("决策次数用尽",),
        "solver_done": ("求解器结束", "模型结束"),
        "wall_budget": ("壁钟",),
    }.get(reason, ())
    for key, cells in [("REPORT.md", report), ("REPORT_BASELINES.md", baseline)]:
        if key == "REPORT_BASELINES.md" and group == "peer-corrected":
            continue
        cell = cells.get((group, label))
        check(bool(cell) and any(term in cell["cell"] for term in reason_text),
              f"{key} reason differs")

    previous_state = vector(initial["initial_robot_state"], 8)
    current_decision = None
    current_controls = 0
    no_control_decisions = []
    invalid_decisions = []
    check(type(initial["success_predicate"]) is bool, "initial predicate is not boolean")
    for event in events[1:]:
        if event["event"] in ("decision", "result") and current_decision is not None:
            if current_controls == 0:
                no_control_decisions.append(current_decision["turn"])
            check(current_controls <= len(current_decision["proposed"]),
                  f'turn {current_decision["turn"]} more controls than proposals')
        if event["event"] == "decision":
            check(np.array_equal(vector(event["state"], 8), previous_state),
                  f'decision {event["turn"]} state differs from previous step')
            current_decision, current_controls = event, 0
            if event["detail"].get("invalid") is True:
                invalid_decisions.append(event["turn"])
        elif event["event"] == "control":
            action = vector(event["applied"], 7)
            check(bool(np.max(np.abs(action)) <= 1), f'step {event["step"]} applied outside range')
            check(type(event["success_predicate"]) is bool, f'step {event["step"]} nonboolean predicate')
            check(current_decision is not None and not current_decision["end"],
                  f'step {event["step"]} without valid decision')
            current_controls += 1
            previous_state = vector(event["state"], 8)

    row = {
        "method": group, "case": label, "seed": result["seed"], "physical_budget": budget,
        "trace_sha256": sha_file(trace), "result_sha256": sha_file(result_path),
        "original_success": result["success"], "terminal_reason": reason,
        "recorded_steps": len(controls), "recorded_first_true": first,
        "recorded_decisions": len(decisions), "no_control_turns": no_control_decisions,
        "invalid_turns": invalid_decisions, "initial_predicate": initial["success_predicate"],
        "gripper_open_commands": sum(event["applied"][6] == -1 for event in controls),
        "start": {key: result[key] for key in START_KEYS},
        "initial_images": result["initial_images"],
        "report": report.get((group, label)), "baseline_report": baseline.get((group, label)),
        "static_errors": errors,
    }
    return row, events


def inspect_start(scene, row):
    from PIL import Image
    from scene import digest, WARMUP_STEPS

    directory = ROOT / "results" / row["method"] / row["case"]
    replay_hashes = {key: getattr(scene, key) for key in HASHES}
    start = {
        "hashes": replay_hashes,
        "hashes_equal": {key: replay_hashes[key] == row["start"][key] for key in HASHES},
        "initial_state_max_abs": float(np.max(np.abs(scene.state() - row["start"]["initial_robot_state"]))),
        "predicate_equal": scene.success == row["initial_predicate"],
        "language_equal": scene.language == row["start"]["language"],
        "budget_equal": scene.budget == row["physical_budget"],
        "physics_equal": {
            "control_hz": scene.env.env.control_freq,
            "mujoco_timestep_s": float(scene.sim.model.opt.timestep),
            "controller": scene.env.robots[0].controller.name, "warmup_steps": WARMUP_STEPS,
        } == row["start"]["physics"],
        "vectors": {},
        "images": {},
    }
    archive = directory / "initial-sim-state.npz"
    if archive.exists():
        with np.load(archive, allow_pickle=False) as stored:
            for key, actual, digest_key in (
                ("fixed", scene.fixed_state_vector, "fixed_state_sha256"),
                ("warm", scene.start_state_vector, "start_state_sha256"),
            ):
                recorded = stored[key]
                start["vectors"][key] = {
                    "equal": bool(np.array_equal(recorded, actual)),
                    "max_abs": float(np.max(np.abs(recorded - actual))) if recorded.shape == actual.shape else None,
                    "archive_hash_equal": digest(recorded) == row["start"][digest_key],
                }
    for camera, actual in scene.images().items():
        path = directory / "rgb" / f"initial-{camera}.png"
        with Image.open(path) as source:
            recorded = np.array(source.convert("RGB"))
        start["images"][camera] = {
            "pixel_max_abs": int(np.max(np.abs(recorded.astype(np.int16) - actual)))
            if recorded.shape == actual.shape else None,
            "rgb_hash_equal": digest(actual) == row["initial_images"][camera]["rgb_sha256"],
            "archive_hash_equal": sha_file(path) == row["initial_images"][camera]["png_sha256"],
        }
    return start


def replay_case(row, events, step_file):
    from evaluate import seed_process
    from scene import Scene

    suite, task, init = row["case"].rsplit("-", 2)
    seed_process(row["seed"])
    scene = Scene(suite, int(task), int(init), row["seed"])
    control_max = np.zeros(8)
    decision_max = np.zeros(8)
    control_exact = 0
    predicate_mismatches = []
    step_mismatches = []
    post_success_continuations = 0
    first = 0 if scene.success else None
    start_time = float(scene.sim.data.time)
    tick_error_max = 0.0
    control_period = 1 / scene.env.env.control_freq
    case_tag = {"method": row["method"], "case": row["case"]}
    try:
        start = inspect_start(scene, row)
        for event in events[1:-1]:
            if event["event"] == "decision":
                decision_max = np.maximum(decision_max, np.abs(scene.state() - vector(event["state"], 8)))
                continue
            if event["event"] != "control":
                continue
            if scene.success or scene.steps >= scene.budget:
                # If replay and evidence diverge, diagnose remaining recorded inputs.
                # The official replay score still stops at its first true or budget.
                scene.raw, _, _, _ = scene.env.step(event["applied"])
                scene.steps += 1
                scene.success = scene.loader.success(scene.env)
                post_success_continuations += 1
            else:
                scene.step(event["applied"])
            if scene.success and first is None:
                first = scene.steps
            if scene.success != event["success_predicate"]:
                predicate_mismatches.append(event["step"])
            if scene.steps != event["step"]:
                step_mismatches.append(event["step"])
            state = scene.state()
            error = np.abs(state - vector(event["state"], 8))
            control_max = np.maximum(control_max, error)
            control_exact += int(not error.any())
            sim_elapsed = float(scene.sim.data.time) - start_time
            tick_error_max = max(tick_error_max, abs(sim_elapsed - scene.steps * control_period))
            print(json.dumps({
                **case_tag, "step": event["step"], "replay_step": scene.steps,
                "recorded_predicate": event["success_predicate"], "replay_predicate": scene.success,
                "replay_state": state.tolist(), "state_abs_error": error.tolist(),
                "replay_sim_elapsed_s": sim_elapsed,
            }), file=step_file)
        return {
            **case_tag, "initial": start, "replayed_steps": scene.steps,
            "replay_first_true": first, "replay_success": first is not None and first <= scene.budget,
            "replay_last_predicate": scene.success,
            "predicate_mismatch_steps": predicate_mismatches, "step_number_mismatches": step_mismatches,
            "diagnostic_continuation_steps": post_success_continuations,
            "sim_time_max_abs_error_s": tick_error_max, "control_state_exact_steps": control_exact,
            "control_state_max_abs": float(control_max.max()),
            "control_state_component_max_abs": control_max.tolist(),
            "decision_state_max_abs": float(decision_max.max()),
            "decision_state_component_max_abs": decision_max.tolist(),
        }
    finally:
        scene.close()


def write_jsonline(stream, row):
    print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=stream, flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--stage", choices=("static", "replay"), required=True)
    args = parser.parse_args()
    from evaluate import FORMAL_CASES
    report = report_cells("REPORT.md")
    baseline = report_cells("REPORT_BASELINES.md")
    if args.stage == "static":
        status = 0
        with (HERE / "static.jsonl").open("x") as output:
            for case in FORMAL_CASES:
                for group in GROUPS:
                    try:
                        row, _ = inspect_case(group, case, report, baseline)
                    except Exception:
                        row = {"method": group, "case": "-".join(map(str, case)),
                               "static_errors": [traceback.format_exc()]}
                    write_jsonline(output, row)
                    print(row["method"], row["case"], row["static_errors"], flush=True)
                    status |= bool(row["static_errors"])
        return int(status)

    from scene import OPENRUA_ROOT
    provenance = {
        "python": sys.version, "executable": sys.executable,
        "versions": {p: metadata.version(p) for p in ("mujoco", "robosuite", "hf-libero", "torch", "numpy", "numba")},
        "input_sha256": {p: sha_file(ROOT / p) for p in
                         ("scene.py", "evaluate.py", "run.sh", "PROTOCOL.md", "REPORT.md", "REPORT_BASELINES.md")},
        "loader_sha256": sha_file(OPENRUA_ROOT / "openrua/robot/sim/bridge/environments/libero.py"),
    }
    (HERE / "environment.json").write_text(json.dumps(provenance, indent=2) + "\n")
    status = 0
    with (HERE / "replay.jsonl").open("x") as output, (HERE / "steps.jsonl").open("x") as step_file:
        for case in FORMAL_CASES:
            for group in GROUPS:
                label = "-".join(map(str, case))
                print(f"START {group} {label}", flush=True)
                try:
                    row, events = inspect_case(group, case, report, baseline)
                    replay = replay_case(row, events, step_file)
                    step_file.flush()
                except Exception:
                    replay = {"method": group, "case": label, "replay_error": traceback.format_exc()}
                    status = 1
                write_jsonline(output, replay)
                print(f"END {group} {label}", replay.get("replay_error", replay.get("control_state_max_abs")),
                      flush=True)
    return status


if __name__ == "__main__":
    raise SystemExit(main())
