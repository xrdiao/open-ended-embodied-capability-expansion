#!/usr/bin/env python3
"""Reconstruct completed trials using exactly their recorded applied vectors."""
from pathlib import Path
import json
import random
import sys

import numpy as np
import torch

from scene import Scene, digest


def replay(directory):
    result = json.loads((directory / "result.json").read_text())
    events = [json.loads(line) for line in (directory / "trace.jsonl").read_text().splitlines()]
    seed = result["seed"]
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    scene = Scene(result["suite"], result["task"], result["init_index"], seed)
    try:
        image_hashes = {name: digest(frame) for name, frame in scene.images().items()}
        expected_rgb = {name: item["rgb_sha256"] for name, item in result["initial_images"].items()}
        vectors = {name: getattr(scene, name) == result[name] for name in
                   ("init_file_state_sha256", "fixed_state_sha256", "start_state_sha256")}
        assert all(vectors.values()), vectors
        assert scene.state().tolist() == result["initial_robot_state"]
        assert image_hashes == expected_rgb and scene.success is False
        assert scene.env.env.control_freq == 20 and scene.sim.model.opt.timestep == 0.002
        assert scene.language == result["language"] and scene.budget == result["physical_budget"]
        ticks, first_true, max_error, time_error = 0, None, 0.0, 0.0
        start_time = scene.sim.data.time
        for event in events:
            if event["event"] == "decision":
                assert scene.state().tolist() == event["state"], (directory, event["turn"])
            if event["event"] != "control":
                continue
            scene.step(event["applied"])
            ticks += 1
            assert scene.steps == event["step"] == ticks
            assert scene.success == event["success_predicate"], (directory, ticks)
            max_error = max(max_error, float(np.max(np.abs(scene.state() - event["state"]))))
            time_error = max(time_error, abs(scene.sim.data.time - start_time - ticks / 20))
            if scene.success:
                first_true = ticks
        assert ticks == result["physical_steps"] and scene.success == result["success"]
        assert max_error == 0 and time_error < 1e-8
        return dict(directory=str(directory), checked_controls=ticks, max_state_abs_error=max_error,
                    max_sim_time_abs_error_s=time_error, first_true_step=first_true, success=scene.success,
                    original_vectors_equal=vectors, initial_rgb_sha256=image_hashes)
    finally:
        scene.close()


if __name__ == "__main__":
    for path in sys.argv[1:]:
        print("AUDIT_REPLAY " + json.dumps(replay(Path(path)), ensure_ascii=False), flush=True)
