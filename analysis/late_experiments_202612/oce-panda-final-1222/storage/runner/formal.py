"""Replay each frozen start exactly once and retain per-start evidence."""
import shutil
import subprocess
import time
import traceback

from common import SCENES, STATES, read, save, sha, tree
from device import sandbox


def run_start(seat, frozen, folder, state, *, offline_probe=False):
    folder.mkdir(parents=True, exist_ok=True)
    result = read(folder / "result.json")
    if result is not None:
        return result
    started = folder / "started.json"
    if started.exists():
        result = {"task_status": "INFRA", "complete": False, "strict": False,
                  "error": "previous attempt interrupted; replay not repeated"}
    else:
        save(started, {"at": time.time(), "seat": seat, "state": state})
        try:
            work = folder / "work"
            shutil.copytree(frozen, work, symlinks=True)
            result = sandbox(work, folder, "bash run.sh", 900, state=state, formal=True,
                             offline_probe=offline_probe)
            robot = result.get("robot_result")
            private = read(folder / "robot/storage_result.json")
            complete = bool(robot and private and not result.get("facility"))
            if complete:
                expected = read(SCENES / "INITIAL_STATES.json")["states"][state]["model_sha256"]
                assert robot["model_sha256"] == expected
                assert robot["state"] == state and 0 <= robot["control_steps"] <= 36000
                review = private["semantic_evaluation_v2"]
                items = review["objects"]
                geometry = private["lid_evaluation"]
                assert len(items) == len(geometry["contained_objects"]) == 7
                status = review["task_status"]
                result.update(
                    task_status=status, complete=True,
                    strict=status == "PASS" and result["rc"] == 0,
                    items_contained=sum(v["center_inside"] and v["envelope_inside"]
                                        for v in items.values()),
                    strict_volume_count=sum(v["strict_volume"] for v in items.values()),
                    lid_closed_stable=geometry["closed_stable_after_release"],
                    grasp_lift=private["grasp_lift"],
                )
            else:
                result.update(task_status="INFRA", complete=False, strict=False)
        except Exception:
            (folder / "formal-exception.log").write_text(traceback.format_exc())
            result = {"task_status": "INFRA", "complete": False, "strict": False,
                      "error": "formal evaluation infrastructure failed"}
    result.update(seat=seat, start_label=state, ended=time.time())
    save(folder / "result.json", result)
    return result


def snapshot_and_diff(baseline, frozen, logs):
    manifest = logs / "candidate.json"
    if (logs / "candidate.diff").exists():
        return sha(manifest)
    save(manifest, tree(frozen))
    temp = logs / "candidate.diff.tmp"
    with temp.open("w") as output, (logs / "diff.stderr").open("w") as error:
        result = subprocess.run(["/usr/bin/git", "-c", "core.quotepath=false", "diff",
            "--no-index", "--no-ext-diff", "--no-textconv", "--binary", "--",
            str(baseline), str(frozen)], cwd=logs, env={"PATH": "/usr/bin:/bin", "LANG": "C.UTF-8",
            "GIT_CONFIG_NOSYSTEM": "1", "GIT_CONFIG_GLOBAL": "/dev/null"},
            stdout=output, stderr=error, check=False)
    if result.returncode not in (0, 1):
        raise RuntimeError(f"git diff returned {result.returncode}")
    temp.replace(logs / "candidate.diff")
    return sha(manifest)


def judge(seat, baseline, frozen, logs, dest, *, offline_probe=False):
    dest.mkdir(parents=True, exist_ok=True)
    candidate = None
    try:
        candidate = snapshot_and_diff(baseline, frozen, logs)
    except Exception:
        (logs / "snapshot-exception.log").write_text(traceback.format_exc())
    starts = {}
    for state in STATES:
        result = run_start(seat, frozen, dest / (state + "-1"), state, offline_probe=offline_probe)
        starts[state] = {k: result.get(k) for k in ("task_status", "complete", "strict", "rc")}
    terminal = {"seat": seat, "candidate_manifest_sha256": candidate, "starts": starts,
                "all_three_strict": all(result["strict"] for result in starts.values())}
    save(dest / "terminal.json", terminal)
    return terminal
