"""Adapt source-paired RGB-D to the existing ground-region observation skill."""

from base64 import b64encode
from io import BytesIO
from math import isfinite

import numpy as np
from PIL import Image

from robot_runtime import Result
from robot_runtime.adapter_support import module
from robot_runtime.cap_types import validate


def observe_ground_regions(session, goal, base_pose, colors, support_height_m):
    """Return geometric candidates and rectified images for caller review."""
    if goal["kind"] != "rgbd" or "base_from_sensor" not in goal:
        return Result("rejected", reason="RGB-D and a camera-to-base transform are required")
    if goal["epoch"] != base_pose["epoch"] or base_pose["child_frame"] != "base_link":
        return Result("rejected", reason="camera and base pose must use the same epoch and base_link")
    if abs(goal["stamp_ns"] - base_pose["stamp_ns"]) > 35_000_000:
        return Result("rejected", reason="camera and base pose source times differ by more than 35 ms")
    validate("PoseEstimate", {
        "frame": "base_link",
        "child_frame": goal["frame"],
        "epoch": goal["epoch"],
        "stamp_ns": goal["stamp_ns"],
        "transform": goal["base_from_sensor"],
    })

    reader = module(session, "go2-ground-region-reading", "floor_regions.py")
    if (not isinstance(colors, list) or not colors
            or any(not isinstance(color, str) or color not in reader.HUE_DEGREES for color in colors)
            or len(set(colors)) != len(colors)):
        return Result("rejected", reason="colors must list unique supported color names")
    if type(support_height_m) not in (int, float) or not isfinite(support_height_m):
        return Result("rejected", reason="a finite observed support height in meters is required")

    rgb = np.asarray(goal["rgb"])
    intrinsics = np.asarray(goal["intrinsics"], dtype=float)
    if not rgb.size or rgb.dtype.kind not in "ui" or rgb.min() < 0 or rgb.max() > 255:
        return Result("rejected", reason="RGB pixels must use RGB8 values")
    if min(intrinsics[0, 0], intrinsics[1, 1]) <= 0:
        return Result("rejected", reason="camera focal lengths must be positive")

    extrinsic = np.asarray(goal["base_from_sensor"], dtype=float)
    pose = np.asarray(base_pose["transform"], dtype=float)
    sample = (
        goal["stamp_ns"], rgb.astype(np.uint8, copy=False), np.asarray(goal["depth"], dtype=float),
        intrinsics, (extrinsic[:3, 3], extrinsic[:3, :3]), (pose[:3, 3], pose[:3, :3]),
    )
    detections = reader.detect_ground_regions(sample, {color: color for color in colors}, support_height_m)
    crops = {}
    for color, detection in detections.items():
        if detection["readable"]:
            stream = BytesIO()
            Image.fromarray(reader.frontoparallel_crop(sample, detection)).save(stream, format="PNG")
            crops[color] = b64encode(stream.getvalue()).decode("ascii")
    value = {
        "frame": base_pose["frame"],
        "epoch": goal["epoch"],
        "stamp_ns": goal["stamp_ns"],
        "detections": detections,
        "rectified_png": crops,
    }
    if crops:
        return Result("effective", value, "rectified region image ready for reading")
    return Result("degraded", value, "no region met the rectified-evidence checks")
