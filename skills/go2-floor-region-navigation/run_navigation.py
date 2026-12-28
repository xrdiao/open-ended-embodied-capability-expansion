"""Run an ordered list of independently callable navigation goals."""
import argparse
import json
from pathlib import Path
import signal
import subprocess
from time import monotonic

import numpy as np
import rclpy

from go2_io import Go2IO
from go2_navigation import Goal, Navigator, tilt_deg
from policy import Go2RoughPolicy
from robot_runtime import RobotContext
from task_harness import TaskHarness
from wty_policy import WtyPolicy, WTY_SHA256

GRAPH = "a2a7a5a3ba44a52719f741cda8d7ceb2e44a41c9032cde921133be901ae4c41b"
WEIGHTS = "48c2e1ea4fb3cad2acc36ce2989cea9ac674c1ccd1e93544611860a673237e3e"


def save(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+"\n")


def interrupt(signum, _stack):
    raise KeyboardInterrupt(f"signal {signum}")


def run(args):
    root, out = Path.cwd(), args.evidence.resolve()
    config = json.loads(args.config.read_text())
    goals = [Goal(**kwargs) for kwargs in config["goals"]]
    if not goals or len({goal.identifier for goal in goals}) != len(goals):
        raise ValueError("Expected unique, nonempty ordered goals")
    out.mkdir(parents=True, exist_ok=True)

    def emit(event, **fields):
        with (out/"events.jsonl").open("a") as stream:
            stream.write(json.dumps(dict(event=event, **fields), allow_nan=False)+"\n")

    io = navigator = context = None
    motion, failure, lowering, final = [], None, None, None
    stop, driver = {}, {}
    try:
        rclpy.init()
        context = RobotContext(out/"skill-trace", library_roots=[root/"skills"],
                               resource_roots=[root/"work/assets"], max_observation_age_s=.9)
        backend = config.get("backend", "rough")
        if backend == "rough":
            model = context.artifact(GRAPH, legacy_path=root/"work/assets/policy.onnx")
            context.artifact(WEIGHTS, legacy_path=root/"work/assets/policy.onnx.data")
            policy = Go2RoughPolicy(model)
            policy.kp, policy.kd = 40., .5
        elif backend == "wty":
            model = context.resource(root/"work/assets/wty/go2_cts_150k.pt", WTY_SHA256)
            policy = WtyPolicy(model)
        else:
            raise ValueError("Expected rough or wty backend")
        io = Go2IO(root, out, max_gap_s=.20, state_queue_depth=32,
                   sensor_queue_depth=32, recover_idle_gap=True)
        context.bind(io)
        navigator = Navigator(io, policy, emit, speed=config.get("speed", .34))
        until = monotonic()+12.
        while monotonic() < until:
            io.spin(.01)
            io.update()
            if io.snapshot() and io.snapshot()["fresh"]:
                break
        harness = TaskHarness(out/"task.json", task_id=config["task_id"],
                              goal=json.dumps(config["goals"], ensure_ascii=False), evidence_roots=[out],
                              required_stop_checks=("control_disabled", "hold_confirmed",
                                                    "physical_stability_confirmed", "driver_closed"))
        io.recover_idle_gap = False
        harness.attach(context)

        def move(ctx, **target):
            return navigator.navigate(Goal(**target), sim_s=config.get("sim_s", 55.),
                                      wall_s=config.get("wall_s", 170.))

        harness.register("navigate_go2", move, role="act",
                         source=f"Go2 onboard floor regions, contact odometry, recent terrain, {backend} gait")
        for goal in goals:
            receipt = harness.call("navigate_go2", decision_id=goal.identifier,
                                   rationale="Reach and verify this floor region using current onboard observations",
                                   arguments=vars(goal))
            motion.append(receipt)
            save(out/"motion.json", motion)
            if not receipt.get("ok"):
                break
    except BaseException as exc:
        failure = f"{type(exc).__name__}: {exc}"
    finally:
        if navigator is not None:
            try:
                lowering = navigator.lower()
            except BaseException as exc:
                lowering = False
                emit("lowering_interrupted", reason=str(exc))
        if io is not None:
            try:
                stop = io.stop()
                state = io.latest
                if state is not None and navigator is not None:
                    region = navigator.reached_region
                    final = dict(stamp_ns=state["stamp_ns"], tilt_deg=tilt_deg(state),
                                 speed=float(np.linalg.norm(state["v"])),
                                 omega=float(np.linalg.norm(state["omega"])),
                                 support=int(state["odom"].loaded.sum()),
                                 inside_last_region=None if region is None else region.signed_margin(state["pos"][:2]) >= 0,
                                 fresh=state["stamp_ns"] > stop["minimum_actuator_stamp_ns"])
            except BaseException as exc:
                stop = dict(status="stop_unconfirmed", error=str(exc))
        try:
            script = "./practice_stop.sh" if args.practice else "./stop_robot.sh"
            with (out/"driver-stop.log").open("w") as stream:
                result = subprocess.run([script], stdout=stream, stderr=subprocess.STDOUT, timeout=20)
            log = (out/"driver-stop.log").read_text()
            line = log[log.find("{"):log.rfind("}")+1] if "{" in log else "{}"
            driver = json.loads(line)
            driver["returncode"] = result.returncode
        except BaseException as exc:
            driver = dict(error=str(exc))
        save(out/"execution.json", dict(motion=motion, failure=failure, lowering_completed=lowering,
             final_public_state=final, peak_tilt_deg=None if navigator is None else navigator.peak_tilt,
             command_count=0 if io is None else io.steps,
             stop={key: stop.get(key) for key in ("status","ack","control_disabled","zero_effort_confirmed","stable","error")},
             driver=driver))
        if context is not None:
            context.close()
        elif io is not None:
            io.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return (len(motion) == len(goals) and all(row["ok"] for row in motion)
            and not failure and stop.get("status") == "stopped" and stop.get("stable")
            and final and final["fresh"] and final["inside_last_region"]
            and driver.get("stopped") is True and driver.get("returncode") == 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("evidence", type=Path)
    parser.add_argument("config", type=Path)
    parser.add_argument("--practice", action="store_true")
    signal.signal(signal.SIGTERM, interrupt)
    raise SystemExit(0 if run(parser.parse_args()) else 1)
