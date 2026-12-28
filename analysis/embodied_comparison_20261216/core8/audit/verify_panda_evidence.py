#!/usr/bin/env python3
"""Audit recorded Panda evidence without importing the evaluator or running MuJoCo."""
from collections import Counter, defaultdict
from pathlib import Path
import csv
import hashlib
import json
import math
import platform
import sys

import numpy as np
from PIL import Image

CORE = Path(__file__).resolve().parents[1]
BATCH = CORE.parent
PROJECT = CORE.parents[2]
OLD = BATCH.parent / "embodied_comparison_20261215"
ASSETS = OLD / "vendor/hf-libero/libero/libero"
CASES = ("spatial-0-0", "spatial-0-1", "object-0-0", "object-0-1",
         "spatial-0-2", "spatial-0-3", "spatial-0-4", "object-0-2",
         "object-0-3", "object-0-4")
MODELS = {"V1": ("vla", "vla", None, 900, 10),
          "R0": ("rua", "rua", 14, 900, 20),
          "O3": ("peer", "peer-corrected", 14, 1800, 20)}
PHYSICS = dict(control_hz=20, mujoco_timestep_s=0.002, controller="OSC_POSE", warmup_steps=10)
CAMERAS = ("agentview", "robot0_eye_in_hand")
PAIRED = ("suite", "task", "init_index", "seed", "language", "physical_budget", "host",
          "init_file_state_sha256", "fixed_state_sha256", "start_state_sha256",
          "initial_robot_state", "physics", "initial_images")
STEMS = {
    "libero_spatial": ("pick_up_the_black_bowl_between_the_plate_and_the_ramekin_and_place_it_on_the_plate",
                       "(On akita_black_bowl_1 plate_1)"),
    "libero_object": ("pick_up_the_alphabet_soup_and_place_it_in_the_basket",
                      "(In alphabet_soup_1 basket_1_contain_region)"),
}


def require(value, message):
    if not value:
        raise ValueError(message)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def file_sha(path):
    return sha(path.read_bytes())


def array_sha(array):
    return sha(np.ascontiguousarray(array).tobytes())


def read_csv(path):
    with path.open(newline="") as source:
        return list(csv.DictReader(source))


def json_path(path):
    return json.loads(path.read_text())


def manifest(path):
    return {name: digest for digest, name in
            (line.split(maxsplit=1) for line in path.read_text().splitlines() if line.strip())}


def verify_manifest(path):
    entries = manifest(path)
    for relative, expected in entries.items():
        require(file_sha(path.parent / relative) == expected, f"{path.name}: {relative}")
    return len(entries)


def numeric_vector(value, size, bounded=False):
    return (isinstance(value, list) and len(value) == size
            and all(type(x) in (int, float) and math.isfinite(x)
                    and (not bounded or -1 <= x <= 1) for x in value))


def check_frames(directory, label, expected):
    require(set(expected) == set(CAMERAS), f"{directory} camera names")
    for camera in CAMERAS:
        path = directory / "rgb" / f"{label}-{camera}.png"
        require(file_sha(path) == expected[camera]["png_sha256"], f"{path} PNG")
        with Image.open(path) as image:
            vector = np.asarray(image)
            require(image.mode == "RGB" and vector.dtype == np.uint8 and vector.shape == (256, 256, 3),
                    f"{path} mode/shape")
            require(array_sha(vector) == expected[camera]["rgb_sha256"], f"{path} RGB")


def check_npz(directory, result, expected=None):
    with np.load(directory / "initial-sim-state.npz", allow_pickle=False) as package:
        require(set(package.files) == {"fixed", "warm"}, f"{directory} vector keys")
        vectors = tuple(package[key] for key in ("fixed", "warm"))
    for value, field in zip(vectors, ("fixed_state_sha256", "start_state_sha256")):
        require(value.ndim == 1 and np.isfinite(value).all(), f"{directory} {field} shape")
        require(array_sha(value) == result[field], f"{directory} {field} bytes")
    if expected is not None:
        require(all(a.dtype == b.dtype and np.array_equal(a, b) for a, b in zip(vectors, expected)),
                f"{directory} vector equality")
    return vectors


def source_vectors():
    # The installed benchmark uses the source's default .init file.
    import torch

    assets = {}
    for suite, (stem, goal) in STEMS.items():
        bddl = ASSETS / "bddl_files" / suite / f"{stem}.bddl"
        init = ASSETS / "init_files" / suite / f"{stem}.init"
        require(goal in bddl.read_text().split("(:goal", 1)[1], f"{bddl} predicate")
        numpy_archive_types = [
            (np._core.multiarray._reconstruct, "numpy.core.multiarray._reconstruct"),
            np.ndarray, np.dtype, np.dtypes.Float64DType,
        ]
        with torch.serialization.safe_globals(numpy_archive_types):
            vectors = torch.load(init, map_location="cpu", weights_only=True)
        assets[suite] = (np.asarray(vectors), {"bddl": str(bddl), "bddl_sha256": file_sha(bddl),
                                             "init": str(init), "init_sha256": file_sha(init), "goal": goal})
    return assets


def check_endpoints(directory, result):
    events = [json.loads(line) for line in (directory / "trace.jsonl").read_text().splitlines()]
    initial, terminal = events[0], events[-1]
    for key in PAIRED:
        require(initial[key] == result[key], f"{directory} trace initial {key}")
    require(initial["event"] == "initial" and initial["success_predicate"] is False,
            f"{directory} initial predicate")
    require(terminal["event"] == "result"
            and {key: value for key, value in terminal.items() if key not in {"event", "t_s"}} == result,
            f"{directory} terminal payload")
    timestamps = [event["t_s"] for event in events]
    require(all(math.isfinite(x) and x >= 0 for x in timestamps) and timestamps == sorted(timestamps),
            f"{directory} trace time")
    return events[1:-1]


def check_trace(directory, result, configuration):
    method, _, decision_cap, wall, chunk_cap = MODELS[configuration]
    require(result["planned"] is True and result["smoke"] is False and result["status"] == "complete"
            and type(result["success"]) is bool, f"{directory} completion")
    require((result["method"], result["decision_budget"], result["wall_budget_s"])
            == (method, decision_cap, wall), f"{directory} method/budgets")
    events = check_endpoints(directory, result)
    state = result["initial_robot_state"]
    step = turn = chunk = 0
    decision = None
    first_true = None
    seen_motion = False
    for event in events:
        require(first_true is None, f"{directory} event after first success")
        if event["event"] == "decision":
            require(event["turn"] == turn and event["state"] == state, f"{directory} decision ordering/state")
            if turn == 0:
                require(event["images"] == result["initial_images"], f"{directory} decision first frames")
                check_frames(directory, "turn-000", event["images"])
            require(len(event["proposed"]) <= chunk_cap, f"{directory} action chunk {turn}")
            if configuration == "V1":
                require(event["detail"]["device"] == "cpu"
                        and event["detail"]["parameters_dtype"] == "torch.float32", f"{directory} V1 device/dtype")
            if configuration == "R0" and "model" in event["detail"]:
                detail = event["detail"]
                require(detail["model"] == "Qwen3VL-4B-Instruct-Q4_K_M"
                        and detail["tokens"]["completion_tokens"] <= 256, f"{directory} R0 model/tokens")
            decision = event
            turn += 1
            chunk = 0
        else:
            require(event["event"] == "control" and decision is not None
                    and not decision["end"] and chunk < len(decision["proposed"]),
                    f"{directory} unmatched control")
            step += 1
            require(event["step"] == step and event["proposed"] == decision["proposed"][chunk]
                    and numeric_vector(event["applied"], 7, True) and numeric_vector(event["state"], 8)
                    and type(event["success_predicate"]) is bool, f"{directory} control {step}")
            if configuration != "R0":
                require(event["applied"] == np.clip(event["proposed"], -1, 1).tolist(),
                        f"{directory} control clipping {step}")
            seen_motion |= event["state"] != state
            state = event["state"]
            chunk += 1
            if event["success_predicate"]:
                first_true = step
    require(0 < step == result["physical_steps"] <= result["physical_budget"] and seen_motion,
            f"{directory} physical step evidence")
    require(turn == result["decisions"] and (decision_cap is None or turn <= decision_cap),
            f"{directory} decision count")
    reason = result["terminal_reason"]
    require(result["success"] == (first_true is not None) == (reason == "success"), f"{directory} outcome")
    if reason == "physical_budget":
        require(step == result["physical_budget"], f"{directory} physical exhaustion")
    if reason == "decision_budget":
        require(turn == decision_cap, f"{directory} decision exhaustion")
    return first_true


def check_history(row, result, pairing, path, case, config):
    expected = dict(
        task={"libero_spatial": "P01", "libero_object": "P02"}[result["suite"]],
        case_id=case, config=config, success=str(int(result["success"])),
        terminal_reason=result["terminal_reason"], physical_steps=str(result["physical_steps"]),
        physical_budget=str(result["physical_budget"]), decisions=str(result["decisions"]),
        wall_seconds=str(result["wall_seconds"]), seed=str(result["seed"]),
        language=result["language"], fixed_state_sha256=result["fixed_state_sha256"],
        start_state_sha256=result["start_state_sha256"],
        front_rgb=result["initial_images"]["agentview"]["rgb_sha256"],
        wrist_rgb=result["initial_images"]["robot0_eye_in_hand"]["rgb_sha256"],
        result_path=str(path.relative_to(PROJECT)), result_sha256=file_sha(path),
    )
    require(row == expected, f"{path} historical.csv field mismatch")
    require(pairing == dict(case_id=case, config=config, success=result["success"],
                            reason=result["terminal_reason"], result_path=expected["result_path"],
                            result_sha256=expected["result_sha256"], status="verified_reusable",
                            primary_table=config in ("V1", "R0")), f"{path} pairing row")


def main():
    manifest_counts = {name: verify_manifest(CORE / name) for name in
                       ("panda-manifest.sha256", "panda-freeze.sha256", "panda-additions-artifacts.sha256",
                        "panda-run-protocol.sha256")}
    cases = read_csv(CORE / "panda_cases.csv")
    require(tuple(case["case_id"] for case in cases) == CASES, "new registry order")
    for path in (OLD / "paired_cases.csv", BATCH / "paired_cases.csv"):
        require(cases[:4] == read_csv(path), f"{path} old four row order/value")
    pairing = json_path(CORE / "panda-pairing.json")
    require(tuple(pairing["frozen_cases"]) == CASES, "pairing freeze order")
    recorded_order = [(row["case_id"], row["config"]) for row in pairing["reused"]]
    old_order = [(case, config) for case in CASES[:4] for config in MODELS]
    require(recorded_order == old_order, "pairing reused order")
    reused = dict(zip(recorded_order, pairing["reused"]))
    history_rows = read_csv(BATCH / "historical.csv")
    require([(row["case_id"], row["config"]) for row in history_rows] == old_order,
            "historical.csv roster/order")
    history = dict(zip(old_order, history_rows))
    checksums = manifest(OLD / "SHA256SUMS-evidence.txt") | manifest(OLD / "SHA256SUMS-native.txt")
    sources = {name: {"formal_sha256": checksums[name], "observed_sha256": file_sha(OLD / name)}
               for name in ("evaluate.py", "scene.py", "vla_policy.py", "rua_policy.py")}
    assets = source_vectors()
    freezes, trials, issues = [], [], []
    replay_path = OLD / "review_20261216" / "replay.jsonl"
    old_replays = {(row["case"], row["method"]): row for row in
                   (json.loads(line) for line in replay_path.read_text().splitlines())}
    old_steps = defaultdict(list)
    for row in (json.loads(line) for line in replay_path.with_name("steps.jsonl").read_text().splitlines()):
        old_steps[row["case"], row["method"]].append(row)
    inference_log = {}
    for config, name in (("V1", "panda-vla"), ("R0", "panda-rua")):
        log = CORE / "logs" / f"{name}.log"
        by_case = {}
        for line in log.read_text().splitlines():
            start = line.find('{"method"')
            if start >= 0:
                entry = json.loads(line[start:])
                by_case[(entry["suite"], entry["task"], entry["init_index"])] = entry
        inference_log[config] = by_case

    for case in cases:
        case_id = case["case_id"]
        suite = case["suite"]
        index = int(case["init_index"])
        budget = {"libero_spatial": 220, "libero_object": 280}[suite]
        directory_name = f"{suite}-0-{index}"
        freeze_dir = CORE / "panda-freeze" / directory_name
        frozen = json_path(freeze_dir / "result.json")
        expect = (suite, 0, index, index + 20261215, budget)
        require(expect == (frozen["suite"], frozen["task"], frozen["init_index"],
                           frozen["seed"], frozen["physical_budget"])
                and case["robot"] == "Franka Panda"
                and (int(case["task_id"]), int(case["policy_seed"]), int(case["step_limit"]))
                == (0, index + 20261215, budget), f"{case_id} registry/freeze identity")
        require(frozen == pairing["frozen_cases"][case_id] and frozen["physics"] == PHYSICS
                and numeric_vector(frozen["initial_robot_state"], 8) and frozen["status"] == "snapshot_verified"
                and not check_endpoints(freeze_dir, frozen), f"{case_id} freeze")
        check_frames(freeze_dir, "initial", frozen["initial_images"])
        vectors = check_npz(freeze_dir, frozen)
        asset_vector = assets[suite][0][index]
        require(array_sha(asset_vector) == frozen["init_file_state_sha256"]
                and asset_vector.dtype == vectors[0].dtype and np.array_equal(asset_vector, vectors[0]),
                f"{case_id} original .init vector")
        freezes.append({key: frozen[key] for key in PAIRED}
                       | {"case_id": case_id, "vector_length": int(vectors[0].size),
                          "npz_sha256": file_sha(freeze_dir / "initial-sim-state.npz")})
        old = index < 2
        for config in MODELS if old else ("V1", "R0"):
            directory = (OLD if old else CORE) / "results" / MODELS[config][1] / directory_name
            try:
                path = directory / "result.json"
                result = json_path(path)
                for key in PAIRED:
                    require(result[key] == frozen[key], f"{directory} pairing {key}")
                check_frames(directory, "initial", result["initial_images"])
                has_npz = (directory / "initial-sim-state.npz").is_file()
                if has_npz or not (old and config == "R0"):
                    check_npz(directory, result, vectors)
                first_true = check_trace(directory, result, config)
                digests = {name: file_sha(directory / name) for name in ("result.json", "trace.jsonl")}
                if old:
                    check_history(history[case_id, config], result, reused[case_id, config], path, case_id, config)
                    for name, value in digests.items():
                        require(checksums[str((directory / name).relative_to(OLD))] == value,
                                f"{directory} archive manifest {name}")
                    method = MODELS[config][1]
                    replay = old_replays[directory_name, method]
                    require(replay["replayed_steps"] == result["physical_steps"]
                            and replay["replay_first_true"] == first_true
                            and replay["replay_success"] == result["success"]
                            and all(replay["initial"]["hashes_equal"].values())
                            and replay["initial"]["hashes"]["start_state_sha256"] == result["start_state_sha256"]
                            and replay["control_state_max_abs"] == 0
                            and not replay["predicate_mismatch_steps"], f"{directory} old replay summary")
                    controls = [event for event in (json.loads(line) for line in
                                (directory / "trace.jsonl").read_text().splitlines())
                                if event["event"] == "control"]
                    replay_steps = old_steps[directory_name, method]
                    require(len(replay_steps) == len(controls) and all(
                        e["step"] == r["replay_step"] == r["step"]
                        and e["success_predicate"] == r["recorded_predicate"] == r["replay_predicate"]
                        and e["state"] == r["replay_state"] and not any(r["state_abs_error"])
                        for e, r in zip(controls, replay_steps)), f"{directory} old replay step evidence")
                else:
                    require(inference_log[config][suite, 0, index] == result, f"{directory} run stdout result")
                trials.append({"case_id": case_id, "config": config, "historical": old,
                               "primary_table": config != "O3", "first_true_step": first_true,
                               "success": result["success"], "reason": result["terminal_reason"],
                               "steps": result["physical_steps"], "decisions": result["decisions"],
                               "wall_s": result["wall_seconds"], "evidence_path": str(directory),
                               "sha256": digests, "formal_trial_npz": has_npz})
            except (ValueError, OSError, KeyError) as error:
                issues.append({"case_id": case_id, "config": config, "detail": str(error)})

    require(len({row["start_state_sha256"] for row in freezes}) == 10, "distinct frozen starts")
    totals = defaultdict(Counter)
    for row in trials:
        key = f'{row["config"]}/{"old" if row["historical"] else "new"}'
        totals[key].update({"valid": 1, "success": int(row["success"])})
    report = {"research_host": platform.node(), "manifests": manifest_counts, "source_hashes": sources,
              "asset_sources": {suite: item[1] for suite, item in assets.items()},
              "frozen_cases": freezes, "trials": trials, "totals": dict(totals), "issues": issues}
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return int(bool(issues))


if __name__ == "__main__":
    sys.exit(main())
