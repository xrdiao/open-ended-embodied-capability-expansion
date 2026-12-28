"""Replay a current task's passive RGB-D evidence and bind visually reviewed readings."""
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from robot_runtime import Result
from robot_runtime.adapter_support import resource


def transform(translation, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix


def observations(path, epoch, row):
    with np.load(path, allow_pickle=False) as capture:
        ns = int(capture["stamp_ns"])
        if ns != row["stamp_ns"]:
            raise ValueError("Camera source stamp differs from the manifest")
        camera = row["camera"]
        image = {
            "kind": "rgbd", "frame": f"{camera}_rgbd_optical", "stamp_ns": ns,
            "epoch": epoch, "rgb": capture["rgb"], "depth": capture["depth"],
            "intrinsics": capture["intrinsics"],
            "base_from_sensor": transform(capture["offset"], capture["camera_rotation"]),
        }
        pose = {
            "frame": "local", "child_frame": "base_link", "stamp_ns": ns, "epoch": epoch,
            "transform": transform(capture["position"], capture["rotation"]),
        }
        return image, pose, float(capture["support_height"])


def run(ctx, goal, inputs, params):
    colors = goal.get("colors")
    if (not isinstance(colors, list) or not colors
            or any(color not in ("green", "blue", "purple") for color in colors)
            or len(set(colors)) != len(colors)):
        return Result("rejected", reason="Supply unique supported colors")
    manifest = resource(ctx, inputs["manifest"])
    relative = manifest.relative_to(ctx.workspace)
    if len(relative.parts) != 3 or relative.parts[0] != "evidence" or manifest.name != "frames.json":
        return Result("rejected", reason="Use the current workspace's run evidence manifest")
    epoch = "replay-" + sha256(manifest.read_bytes()).hexdigest()[:16]
    frames = {}
    for row in json.loads(manifest.read_text()):
        camera, ns = row["camera"], row["stamp_ns"]
        stem = row["stem"]
        if (camera not in ("front", "down") or type(ns) is not int or ns <= 0
                or stem != f"{camera}-{ns}" or stem in frames
                or row.get("control_disabled") is not True):
            return Result("rejected", reason="Invalid passive source frame manifest")
        image, pose, support = observations(resource(ctx, manifest.parent / f"{stem}.npz"), epoch, row)
        check = ctx.call("go2-ground-region-reading", image, base_pose=pose, colors=colors,
                         support_height_m=support)
        if check.status not in ("effective", "degraded"):
            return Result(check.status, reason=check.reason)
        frames[stem] = check.value
    readings = {}
    verified_sources = {}
    for color, review in inputs.get("reviews", {}).items():
        if color not in colors or type(review["reading"]) is not int:
            return Result("rejected", reason="Review requires a requested color and an integer")
        sources = review["sources"]
        if (len(set(sources)) != len(sources)
                or any(stem not in frames or color not in frames[stem]["rectified_png"] for stem in sources)
                or len({frames[stem]["stamp_ns"] for stem in sources}) < 2):
            return Result("rejected", reason="Review requires two readable source-distinct crops of the same color")
        readings[color] = review["reading"]
        verified_sources[color] = sources
    status = "effective" if set(readings) == set(colors) else "degraded"
    return Result(status, {"readings": readings, "verified_sources": verified_sources, "frames": frames},
                  "Source-bound visual reviews; unresolved colors omitted")

