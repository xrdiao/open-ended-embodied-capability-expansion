"""Collect source-paired images of colored floor regions with effort disabled."""
from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
import signal
import subprocess
from time import monotonic

import numpy as np
from PIL import Image

from floor_regions import HUE_DEGREES, detect_ground_regions, frontoparallel_crop


def scan(sample, support_height, colors):
    detections = detect_ground_regions(sample, {color: color for color in colors}, support_height)
    crops = {
        color: frontoparallel_crop(sample, detection)
        for color, detection in detections.items() if detection["readable"]
    }
    return detections, crops


def write_json(path, value):
    staged = path.with_suffix(".tmp")
    staged.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
    staged.replace(path)


def record_frames(io, output, colors):
    from observe import frame, project

    results = []
    last = {"front": 0, "down": 0}
    counts = dict.fromkeys(last, 0)
    deadline = monotonic() + 20
    while monotonic() < deadline and min(counts.values()) < 4:
        io.spin()
        state = io.update()
        snapshot = io.snapshot()
        if io.enabled is True:
            raise RuntimeError("Enabled control observed during passive acquisition")
        if io.fault:
            raise RuntimeError(io.fault)
        if state is None or io.enabled is not False or not snapshot["fresh"]:
            continue
        for camera in counts:
            if counts[camera] == 4:
                continue
            sample = frame(io, camera, after=last[camera])
            if sample is None or not 0 <= io.clock - sample[0] <= 400_000_000:
                continue
            ns, rgb, depth, intrinsics, (offset, camera_rotation), (position, rotation) = sample
            loaded = state["odom"].soles_world[state["odom"].loaded, 2]
            heights = np.sort(project(sample, stride=4)[:, 2])
            if len(heights) < 30:
                continue
            boundaries = np.arange(heights[0], heights[-1] + .06, .04)
            bins, _ = np.histogram(heights, bins=boundaries)
            candidates = np.argsort(bins)[::-1]
            floor_height = None
            for idx in candidates:
                midpoint = (boundaries[idx] + boundaries[idx + 1]) / 2
                if loaded.size and abs(midpoint - np.median(loaded)) > .25:
                    continue
                if not loaded.size and not .04 < position[2] - midpoint < .35:
                    continue
                in_band = heights[(heights >= boundaries[idx]) & (heights < boundaries[idx + 1])]
                if len(in_band) >= 25:
                    floor_height = float(np.median(in_band))
                    break
            if floor_height is None:
                continue

            stem = f"{camera}-{ns}"
            np.savez_compressed(output / f"{stem}.npz", rgb=rgb, depth=depth, intrinsics=intrinsics,
                                offset=offset, camera_rotation=camera_rotation, position=position,
                                rotation=rotation, stamp_ns=ns, support_height=floor_height)
            Image.fromarray(rgb).save(output / f"{stem}.png")
            detections, crops = scan(sample, floor_height, colors)
            for color, crop in crops.items():
                Image.fromarray(crop).save(output / f"{stem}-{color}.png")
            results.append({"camera": camera, "stamp_ns": ns, "stem": stem,
                            "support_height_m": floor_height, "detections": detections,
                            "crops": sorted(crops), "control_disabled": True})
            last[camera] = ns
            counts[camera] += 1
    write_json(output / "frames.json", results)
    return {"ok": bool(results), "frames": counts, "colors_with_crops": sorted({
        color for row in results for color in row["crops"]
    })}


def close_driver(workspace, output, practice):
    name = "practice_stop.sh" if practice else "stop_robot.sh"
    reply = subprocess.run(["./" + name], cwd=workspace, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, text=True, timeout=20, check=False)
    path = output / "driver-stop.log"
    path.write_text(reply.stdout)
    try:
        receipt = json.loads(reply.stdout)
    except json.JSONDecodeError:
        receipt = {}
    return {"closed": reply.returncode == 0 and receipt.get("stopped") is True,
            "receipt": receipt, "evidence": [str(path)]}


def capture(workspace, output, colors, practice, run):
    import rclpy
    from go2_io import Go2IO
    from robot_runtime import RobotContext
    from robot_runtime.cap_dispatch import run_binding
    from task_harness import TaskHarness

    output.mkdir(parents=True, exist_ok=True)
    formal_report = output / "result.json"
    if not practice:
        write_json(formal_report, {"readings": {}})
    harness = TaskHarness(workspace / "work/go2_region_read/task.json",
                          task_id=workspace.name, goal=(workspace / "TASK.txt").read_text(),
                          evidence_roots=[workspace / "work", workspace / "evidence"],
                          required_stop_checks=("control_disabled", "hold_confirmed", "driver_closed"))
    if run_binding(workspace).get("run") != run:
        raise RuntimeError("Launch receipt and active ROS connection differ")
    stop = {}
    driver = {}
    result = {}
    try:
        rclpy.init()
        io = Go2IO(workspace, output, max_gap_s=.21, recover_idle_gap=True)
        try:
            with RobotContext(output / "skill-trace", library_roots=[workspace / "skills"]) as ctx:
                ctx.bind(io)
                try:
                    deadline = monotonic() + 15
                    while monotonic() < deadline:
                        io.spin()
                        state = io.update()
                        if state is not None and io.enabled is False and io.snapshot()["fresh"]:
                            break
                    else:
                        raise TimeoutError("No fresh source-aligned state with control disabled")
                    harness.attach(ctx)
                    harness.register("observe_floor_regions",
                                     lambda context: record_frames(io, output, colors),
                                     role="observe",
                                     source="go2-onboard-gauge-inspection/observe.py + go2-ground-region-reading/floor_regions.py")
                    result["acquisition"] = harness.call(
                        "observe_floor_regions", decision_id=f"{run}-passive-acquisition",
                        rationale="Collect front and down views with control disabled and distinct camera source stamps",
                    )
                finally:
                    stop = io.stop()
                    if harness.runtime is not None:
                        def close_bound_driver():
                            nonlocal driver
                            driver = close_driver(workspace, output, practice)
                            return driver

                        harness.stop_session(
                            stop=lambda: stop, close_driver=close_bound_driver,
                            verify_physical=lambda: {
                                "confirmed": stop["stable"], "epoch": io.epoch,
                                "source_stamp_ns": stop["samples"][-1]["stamp_ns"] if stop["samples"] else None,
                                "evidence": [output / "stop.json"],
                            },
                            reason="End passive RGB-D acquisition",
                        )
        finally:
            result["effort_commands_published"] = io.steps
    except (Exception, KeyboardInterrupt) as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        if stop.get("ack") and not driver:
            driver = close_driver(workspace, output, practice)
        if rclpy.ok():
            rclpy.shutdown()
        result.update(run=run, stop=stop, driver=driver)
        write_json(output / "execution.json", result)
    return result


def submit(output, reviews, colors):
    frames = json.loads((output / "frames.json").read_text())
    by_stem = {row["stem"]: row for row in frames}
    readings = {}
    evidence = {}
    for color, review in reviews.items():
        if color not in colors or type(review["reading"]) is not int:
            raise ValueError("Review requires a requested color and an integer")
        sources = review["sources"]
        if len(set(sources)) != len(sources):
            raise ValueError("Duplicate frame in review")
        verified = []
        for stem in sources:
            row = by_stem[stem]
            if color not in row["crops"]:
                raise ValueError("A verified review requires a color-bound crop")
            path = output / f"{stem}-{color}.png"
            verified.append({"stamp_ns": row["stamp_ns"], "frame": stem,
                             "crop_sha256": sha256(path.read_bytes()).hexdigest()})
        if len({row["stamp_ns"] for row in verified}) < 2:
            raise ValueError("Review requires two source-distinct observations")
        readings[color] = review["reading"]
        evidence[color] = verified
    write_json(output / "review-evidence.json", evidence)
    write_json(output / "result.json", {"readings": readings})
    return readings


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--run")
    parser.add_argument("--practice", action="store_true")
    parser.add_argument("--review", type=Path)
    parser.add_argument("--colors", nargs="+", choices=HUE_DEGREES, default=list(HUE_DEGREES))
    args = parser.parse_args()
    if args.review:
        print(json.dumps(submit(args.output, json.loads(args.review.read_text()), args.colors)))
    elif args.run:
        def interrupt(signum, _frame):
            raise KeyboardInterrupt(f"signal {signum}")

        signal.signal(signal.SIGTERM, interrupt)
        result = capture(Path.cwd(), args.output.resolve(), args.colors, args.practice, args.run)
        print(json.dumps({key: val for key, val in result.items() if key != "stop"}), flush=True)
        raise SystemExit(0 if result.get("driver", {}).get("closed") and "error" not in result else 1)
    else:
        parser.error("Supply --run or --review")
