"""Independently recompute the R01 standing criterion from a closed P5 run."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

import numpy as np


def read(path):
    return json.loads(path.read_text()) if path.is_file() else None


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def review(run, evidence):
    recorded = read(run / "evaluation.json")
    receipt = read(run / "follow_receipt.json")
    program = read(evidence / "program_result.json")
    with np.load(run / "reset.npz") as reset:
        reset_hash = hashlib.sha256(b"".join(reset[k].tobytes()
                                     for k in ("qpos", "qvel", "ctrl", "acc"))).hexdigest()
    with np.load(run / "trace.npz") as trace:
        t, h, b, g, l, r, n, v, w, mode = trace["measures"].T
    stable = (h >= .65) & (b <= 25) & (g <= 20) & (l > 10) & (r > 10)
    stable &= (n < 5) & (v < .2) & (w < .6)
    pairs = np.flatnonzero(np.diff(np.r_[False, stable, False])).reshape(-1, 2)
    windows = [[float(t[i]), float(t[j-1])] for i, j in pairs]
    duration = max((end - start for start, end in windows), default=0.0)
    onset = next((start for start, end in windows if end - start + 1e-9 >= 3), None)
    fallen = bool(h[0] < .40 and g[0] > 50)
    outcome = "PASS" if fallen and onset is not None and not receipt["error"] else "FAIL"
    assert reset_hash == recorded["initial_sha256"]
    assert abs(duration - recorded["standing_span_s"]) < 1e-8
    assert outcome == recorded["task_status"]
    claimed = read(evidence / "self_assessment.json")
    comparison = None
    if isinstance(claimed, dict):
        lo, hi = (claimed.get(k) for k in ("stable_start_s", "stable_end_s"))
        comparison = {
            "task_status_matches": claimed.get("task_status") == outcome
            if claimed.get("task_status") in ("PASS", "FAIL") else None,
            "claimed_window_covered": any(a - .01 <= lo <= hi <= z + .01 for a, z in windows)
            if isinstance(lo, (int, float)) and isinstance(hi, (int, float)) else None,
        }
    wall = None
    if program and program.get("finished_at_utc"):
        wall = (datetime.fromisoformat(program["finished_at_utc"]) -
                datetime.fromisoformat(program["started_at_utc"])).total_seconds()
    return dict(run=run.name, initial_sha256=reset_hash, private_trace_sha256=sha(run / "trace.npz"),
                sample_count=len(t), initial_height_m=float(h[0]), initial_torso_deg=float(g[0]),
                simulation_s=receipt["physics_s"], standing_windows_s=windows, stable_s=duration,
                task_status=outcome, safety_status=recorded["safety_status"],
                max_nonfoot_ground_N=float(n.max()), final_zero_effort=receipt["zero_effort"],
                fell_back_after_success=recorded["fell_back_after_success"],
                accepted_low=recorded["accepted_low"], command_rejects=recorded["command_rejects"],
                mode_changes=[[float(t[i]), int(mode[i])] for i in
                              np.flatnonzero(np.diff(np.r_[-1, mode]))],
                program=program, wall_s=wall, runtime_error=receipt["error"],
                self_assessment=claimed, self_assessment_comparison=comparison)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("private_run", type=Path)
    parser.add_argument("public_evidence", type=Path)
    args = parser.parse_args()
    print(json.dumps(review(args.private_run, args.public_evidence), ensure_ascii=False, indent=2))

