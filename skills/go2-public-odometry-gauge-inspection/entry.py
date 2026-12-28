"""Replay a same-run Go2 capture using only its visible scale calibration."""
import json
from pathlib import Path

import numpy as np

from robot_runtime import Result, RobotContext
from robot_runtime.adapter_support import module, resource


def run(ctx, goal, inputs, params):
    session = ctx.capabilities() if isinstance(ctx, RobotContext) else ctx
    if set(inputs) == {"receipt", "calibration"}:
        return read_one(session, goal, inputs)
    if set(inputs) != {"reviews"} or not isinstance(goal, dict) or not isinstance(goal.get("run"), str):
        return Result("rejected", reason="Supply one receipt and calibration, or same-run reviews")
    reviews = inputs["reviews"]
    if not isinstance(reviews, list) or not reviews:
        return Result("rejected", reason="A report requires a nonempty review list")

    run_dir = session.workspace.resolve() / "evidence" / goal["run"]
    if run_dir.parent != session.workspace.resolve() / "evidence":
        return Result("rejected", reason="Use one current run identifier")
    readings = {}
    for review in reviews:
        if not isinstance(review, dict) or set(review) != {"target_id", "receipt", "calibration"}:
            return Result("rejected", reason="Each review requires a target, receipt, and visible calibration")
        target = review["target_id"]
        if not isinstance(target, str) or target in readings:
            return Result("rejected", reason="Use one review per target")
        if resource(session, review["receipt"]).parent != run_dir:
            return Result("rejected", reason="All reviews must come from the declared run")
        result = read_one(session, {"target_id": target}, {
            "receipt": review["receipt"], "calibration": review["calibration"]
        })
        if result.status != "effective":
            return result
        value = result.value
        readings[target] = dict(target_id=target, value=round(value["value"], 1),
                                unit=value["unit"], capture_ids=[value["capture_id"]])
    return Result("effective", dict(schema="go2_suite_report_v1",
                                    readings=[readings[target] for target in sorted(readings)]))


def read_one(session, goal, inputs):
    path = resource(session, inputs["receipt"])
    root = session.workspace.resolve()
    if (not isinstance(goal, dict) or not path.is_relative_to(root/"evidence")
            or path.suffix != ".json"):
        return Result("rejected", reason="Use a receipt from the current workspace evidence")
    record = json.loads(path.read_text())
    if not isinstance(record, dict):
        return Result("rejected", reason="Capture receipt must be an object")
    receipt = record.get("response", record)
    target = receipt.get("target_id")
    capture_id = receipt.get("capture_id")
    public = Path(receipt.get("public_directory", ""))
    if (target != goal.get("target_id") or not capture_id
            or public.parts != ("evidence", "captures", path.parent.name, capture_id)):
        return Result("rejected", reason="Capture, target and current run receipt do not agree")
    if record is not receipt:
        return Result("rejected", reason="Pass the unchanged public response object")
    decoder = module(session, "analog-gauge-reading", "rectify_public_capture.py")
    reader = module(session, "analog-gauge-reading", "read_gauge.py")
    needle = module(session, "analog-gauge-reading", "read_visible_dial.py")

    calibration = inputs["calibration"]
    info, rgb, depth, intrinsics = decoder.decode_capture(path, root)
    image, geometry = decoder.rectify(rgb, depth, intrinsics, calibration["dial"])
    ends = needle.axis_from_red(np.asarray(image), calibration["crop"],
                         contrast=calibration.get("contrast", 1.8),
                         min_red=calibration.get("min_red", 95.))
    near = int(np.argmin(np.linalg.norm(ends-calibration["near_pivot"], axis=1)))
    ticks = sorted(calibration["ticks"])
    if len(ticks) < 2 or len({row[0] for row in ticks}) != len(ticks):
        return Result("rejected", reason="At least two distinct visible tick labels are required")
    for (a, *point_a), (b, *point_b) in zip(ticks, ticks[1:]):
        if not 0 <= a < b <= 100:
            return Result("rejected", reason="Go2 pressure gauge calibration is outside 0–100")
        try:
            result = reader.read_between_ticks(
                pivot=ends[near].tolist(), tip=ends[1-near].tolist(),
                tick_a=point_a, tick_b=point_b, value_a=a, value_b=b,
                clockwise=calibration["clockwise"])
        except ValueError:
            continue
        return Result("effective", dict(
            target_id=target, capture_id=capture_id, unit="scale_0_100",
            source_stamp_s=info["stamp_s"], value=result["value"],
            fraction=result["fraction"], sector_deg=result["sector_deg"],
            fit_rms_m=geometry["fit_rms_m"]))
    return Result("rejected", reason="Pointer is not bracketed by the visible calibrated ticks")
