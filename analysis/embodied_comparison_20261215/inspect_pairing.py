#!/usr/bin/env python3
"""Record equality of state, RGB content and PNG transport for the frozen starts."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image

parser = argparse.ArgumentParser()
parser.add_argument("reference", type=Path)
parser.add_argument("compared", type=Path, nargs="+")
args = parser.parse_args()
cameras = ("agentview", "robot0_eye_in_hand")


def reading(path):
    with path.open() as handle:
        return json.load(handle)


def compare_pixels(first, second):
    a = np.asarray(Image.open(first), dtype=np.int16)
    b = np.asarray(Image.open(second), dtype=np.int16)
    d = np.abs(a - b)
    return {"max_channel_delta": int(d.max()), "mean_channel_delta": float(d.mean()),
            "different_pixels": int(np.any(d != 0, axis=-1).sum()),
            "png_equal": first.read_bytes() == second.read_bytes(),
            "reference_rgb_sha256": hashlib.sha256(a.astype(np.uint8).tobytes()).hexdigest(),
            "compared_rgb_sha256": hashlib.sha256(b.astype(np.uint8).tobytes()).hexdigest()}


for ref_path in sorted(args.reference.glob("*/result.json")):
    case = ref_path.parent.name
    ref = reading(ref_path)
    for directory in args.compared:
        compared_path = directory / case / "result.json"
        if not compared_path.is_file():
            continue
        entry = reading(compared_path)
        comparison = {
            "case": case, "reference": str(args.reference), "compared": str(directory),
            "starting_hashes": [ref.get("start_state_sha256"), entry.get("start_state_sha256")],
        }
        for key in ("init_file_state_sha256", "fixed_state_sha256", "start_state_sha256",
                    "initial_robot_state", "language", "physics", "physical_budget"):
            comparison[key + "_equal"] = key in ref and key in entry and ref[key] == entry[key]
        a_path = ref_path.parent / "initial-sim-state.npz"
        b_path = compared_path.parent / "initial-sim-state.npz"
        if a_path.is_file() and b_path.is_file():
            with np.load(a_path) as a, np.load(b_path) as b:
                comparison["warm_state_max_abs_delta"] = float(np.abs(a["warm"] - b["warm"]).max())
        comparison["images"] = {
            camera: compare_pixels(ref_path.parent / "rgb" / f"initial-{camera}.png",
                                   compared_path.parent / "rgb" / f"initial-{camera}.png")
            for camera in cameras
        }
        print(json.dumps(comparison, ensure_ascii=False))
