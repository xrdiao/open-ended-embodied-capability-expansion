#!/usr/bin/env python3
"""Run frozen LIBERO cases. Scoring and raw evidence stay on the evaluator."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import resource
import time
import traceback

import numpy as np
from PIL import Image

from peer_channel import PeerChannel, atomic_json
from scene import ROOT, Scene, digest

FORMAL_CASES = [("libero_spatial", 0, 0), ("libero_spatial", 0, 1),
                ("libero_object", 0, 0), ("libero_object", 0, 1)]
SMOKE_CASE = ("libero_spatial", 1, 3)
SEED = 20261215


def seed_process(seed):
    import random
    import torch
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)


def save_views(scene, directory, label):
    directory.mkdir(parents=True, exist_ok=True)
    hashes = {}
    for key, frame in scene.images().items():
        assert frame.shape == (256, 256, 3) and frame.dtype == np.uint8
        encoded = directory / f"{label}-{key}.png"
        Image.fromarray(frame).save(encoded)
        hashes[key] = {"rgb_sha256": digest(frame),
                       "png_sha256": hashlib.sha256(encoded.read_bytes()).hexdigest()}
    return hashes


def smoke_controls(scene, record):
    def phase(label, actions):
        start = scene.state()
        for action in actions:
            scene.step(action)
            record("control", phase=label, step=scene.steps, action=action, state=scene.state().tolist(),
                   success_predicate=scene.success)
        return start, scene.state()

    start, moved = phase("normalized_x", [[0.4, 0, 0, 0, 0, 0, -1]] * 5)
    opened, closed = phase("gripper_close", [[0, 0, 0, 0, 0, 0, 1]] * 15)
    _, reopened = phase("gripper_open", [[0, 0, 0, 0, 0, 0, -1]] * 15)
    metrics = {"delta_x_m": float(moved[0] - start[0]), "fingers_open": opened[6:].tolist(),
               "fingers_closed": closed[6:].tolist(), "fingers_reopened": reopened[6:].tolist()}
    assert 0.002 < metrics["delta_x_m"] < 0.15, metrics
    assert np.linalg.norm(closed[6:]) < np.linalg.norm(opened[6:]) - .003, metrics
    assert np.linalg.norm(reopened[6:]) > np.linalg.norm(closed[6:]) + .003, metrics
    assert not scene.success
    return metrics


def run_case(args, case, policy, result_dir):
    suite, task, init = case
    seed = SEED + task * 100 + init
    seed_process(seed)
    started = time.monotonic()
    summary = {"method": args.method, "suite": suite, "task": task, "init_index": init,
               "seed": seed, "planned": True, "smoke": args.smoke,
               "host": os.uname().nodename, "decision_budget": args.turns,
               "wall_budget_s": args.wall_seconds, "model_setup_seconds": args.model_setup_seconds,
               "success": None, "status": "infrastructure_error"}
    scene = channel = None
    decisions = 0
    inference_seconds = 0.0
    with (result_dir / "trace.jsonl").open("x") as trace:
        def record(event, **payload):
            trace.write(json.dumps({"event": event, "t_s": time.monotonic() - started, **payload},
                                   ensure_ascii=False) + "\n")
            trace.flush()

        try:
            scene = Scene(suite, task, init, seed)
            images = save_views(scene, result_dir / "rgb", "initial")
            if hasattr(scene, "start_state_vector"):
                np.savez_compressed(result_dir / "initial-sim-state.npz",
                                    fixed=scene.fixed_state_vector, warm=scene.start_state_vector)
            summary.update(language=scene.language, physical_budget=scene.budget, initial_images=images,
                           init_file_state_sha256=scene.init_file_state_sha256,
                           fixed_state_sha256=scene.fixed_state_sha256,
                           start_state_sha256=scene.start_state_sha256,
                           initial_robot_state=scene.state().tolist(),
                           physics={"control_hz": scene.env.env.control_freq,
                                    "mujoco_timestep_s": float(scene.sim.model.opt.timestep),
                                    "controller": "OSC_POSE", "warmup_steps": 10})
            record("initial", **summary, success_predicate=scene.success)
            if args.method == "snapshot":
                summary["status"] = "snapshot_verified"
            elif args.method == "smoke":
                metrics = smoke_controls(scene, record)
                seed_process(seed)
                replay = Scene(suite, task, init, seed)
                try:
                    replay_hashes = save_views(replay, result_dir / "rgb", "reset-replay")
                    same = replay.start_state_sha256 == scene.start_state_sha256 and replay_hashes == images
                    assert same, {"original": scene.start_state_sha256, "replay": replay.start_state_sha256}
                finally:
                    replay.close()
                summary.update(smoke_metrics=metrics | {"reset_reproduced": same}, status="smoke_passed")
            else:
                if args.method == "peer":
                    channel = PeerChannel(args.exchange)
                else:
                    policy.reset()
                deadline = time.monotonic() + args.wall_seconds
                reason = "physical_budget"
                while not scene.success and scene.steps < scene.budget:
                    if time.monotonic() >= deadline:
                        reason = "wall_budget"
                        break
                    if args.turns is not None and decisions >= args.turns:
                        reason = "decision_budget"
                        break
                    turn_images = save_views(scene, result_dir / "rgb", f"turn-{decisions:03d}")
                    offset = time.monotonic()
                    if channel is None:
                        stop, actions, detail = policy.take(scene, decisions, deadline)
                    else:
                        stop, actions, detail = channel.take(scene, decisions, deadline)
                    spent = time.monotonic() - offset
                    inference_seconds += spent
                    record("decision", turn=decisions, latency_s=spent, state=scene.state().tolist(),
                           proposed=actions, detail=detail, end=stop, images=turn_images)
                    decisions += 1
                    if stop or time.monotonic() >= deadline:
                        reason = stop or "wall_budget"
                        break
                    for action in actions:
                        if scene.steps >= scene.budget or scene.success:
                            break
                        command = policy.control(scene, action) if args.method == "rua" else action
                        applied = np.clip(command, -1, 1).tolist()
                        scene.step(applied)
                        record("control", step=scene.steps, proposed=action, applied=applied,
                               state=scene.state().tolist(), success_predicate=scene.success)
                if scene.success:
                    reason = "success"
                elif not scene.steps and args.method == "peer" and reason == "wall_budget":
                    reason = "solver_unavailable"
                completed = reason != "solver_unavailable"
                summary.update(status="complete" if completed else reason, terminal_reason=reason,
                               success=bool(scene.success) if completed else None)
            save_views(scene, result_dir / "rgb", "final")
        except Exception:
            summary["exception"] = traceback.format_exc()
            print(summary["exception"], flush=True)
        finally:
            if channel:
                channel.close()
            if scene:
                summary["physical_steps"] = scene.steps
                scene.close()
            summary.update(wall_seconds=time.monotonic() - started, decisions=decisions,
                           policy_wait_seconds=inference_seconds,
                           peak_process_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
            record("result", **summary)
            atomic_json(result_dir / "result.json", summary)
            print(json.dumps(summary, ensure_ascii=False), flush=True)
    return summary


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("method", choices=("smoke", "snapshot", "vla", "rua", "peer"))
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--index", type=int, choices=range(4))
    parser.add_argument("--exchange", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--wall-seconds", type=int, default=900)
    parser.add_argument("--turns", type=int)
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--url", default="http://127.0.0.1:18931")
    args = parser.parse_args()
    if args.method == "peer" and (args.index is None or args.exchange is None):
        parser.error("The public solver requires one case index and a fresh exchange path.")
    if args.method == "smoke":
        args.smoke = True
    if args.method == "rua" and args.turns is None:
        args.turns = 14
    if args.smoke and args.method != "smoke" and args.turns is None:
        args.turns = 2
    policy = None
    model_start = time.monotonic()
    if args.method == "vla":
        from vla_policy import SmolVLA
        policy = SmolVLA(args.device)
    elif args.method == "rua":
        from rua_policy import LocalRUA
        policy = LocalRUA(args.url)
    args.model_setup_seconds = time.monotonic() - model_start if policy is not None else None
    print(json.dumps({"event": "process_setup", "method": args.method,
                      "model_setup_seconds": args.model_setup_seconds}), flush=True)
    cases = [SMOKE_CASE] if args.smoke else FORMAL_CASES
    if args.index is not None and not args.smoke:
        cases = [cases[args.index]]
    errors = 0
    for case in cases:
        dest = args.out / ("-".join(map(str, case)))
        existing = dest / "result.json"
        if existing.exists():
            print(f"Existing result preserved: {existing}", flush=True)
            continue
        dest.mkdir(parents=True, exist_ok=False)
        row = run_case(args, case, policy, dest)
        errors += row["status"] == "infrastructure_error"
    return int(bool(errors))


if __name__ == "__main__":
    raise SystemExit(main())
