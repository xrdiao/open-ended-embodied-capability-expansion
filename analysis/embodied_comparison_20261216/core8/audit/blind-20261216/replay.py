#!/usr/bin/env python3
"""Read completed formal trajectories. Replay recorded controls in isolated audit plants."""
import hashlib
import json
from pathlib import Path
import platform
import random
import resource
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
SEATS = ROOT / "channel/seats"
PANDA = ("p01-0-o1", "p01-0-o2", "p01-0-c1", "p01-1-o1", "p01-1-o2", "p01-1-c1")
VECTORS = ("init_file_state_sha256", "fixed_state_sha256", "start_state_sha256")
CAMERAS = ("overhead", "overview", "wrist")


def read(path):
    return json.loads(path.read_text())


def lines(path):
    with path.open() as src:
        return [json.loads(line) for line in src]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def emit(obj):
    print("AUDIT " + json.dumps(obj, ensure_ascii=False), flush=True)


def matches_arrays(first, second):
    with np.load(first, allow_pickle=False) as a, np.load(second, allow_pickle=False) as b:
        return a.files == b.files and all(a[k].dtype == b[k].dtype and np.array_equal(a[k], b[k])
                                          for k in a.files)


def panda(seat):
    from scene import Scene, digest as array_digest
    import torch

    source = SEATS / seat / "private"
    result = read(source / "result.json")
    index = result["init_index"]
    frozen_path = ROOT / "panda-freeze" / f"libero_spatial-0-{index}"
    target = read(frozen_path / "result.json")
    formal = [r for r in lines(source / "trajectory.jsonl") if r["stage"] == "formal"]
    initial, terminal = formal[0], formal[-1]
    controls = [r for r in formal if r["event"] == "control"]
    assert initial["event"] == "initial" and initial["success_predicate"] is False
    assert terminal["event"] == "result"
    assert {k:v for k,v in terminal.items() if k not in ("time","event","stage")} == result
    assert sum(r["event"] == "initial" for r in formal) == 1
    assert sum(r["event"] == "result" for r in formal) == 1
    for key in (*VECTORS,"suite","task","init_index","seed","physical_budget","language","physics",
                "initial_robot_state","initial_images"):
        assert initial[key] == result[key] == target[key], (seat,key)
    assert target["physics"] == dict(control_hz=20,mujoco_timestep_s=.002,controller="OSC_POSE",warmup_steps=10)
    assert matches_arrays(source/"initial-sim-state.npz",frozen_path/"initial-sim-state.npz")
    assert len(controls) == result["physical_steps"] <= target["physical_budget"]
    random.seed(result["seed"])
    np.random.seed(result["seed"])
    torch.manual_seed(result["seed"])
    scene = Scene(result["suite"],0,index,result["seed"])
    try:
        from PIL import Image
        assert all(getattr(scene,k)==target[k] for k in VECTORS)
        assert scene.state().tolist()==initial["initial_robot_state"] and scene.success is False
        assert scene.env.env.control_freq == 20 and scene.sim.model.opt.timestep == .002
        for camera, frame in scene.images().items():
            path = source/"rgb"/f"initial-{camera}.png"
            assert digest(path) == target["initial_images"][camera]["png_sha256"]
            assert array_digest(frame) == target["initial_images"][camera]["rgb_sha256"]
            with Image.open(path) as image:
                assert np.array_equal(frame,np.asarray(image.convert("RGB")))
        with np.load(source/"initial-sim-state.npz",allow_pickle=False) as vectors:
            assert np.array_equal(vectors["fixed"],scene.fixed_state_vector)
            assert np.array_equal(vectors["warm"],scene.start_state_vector)
        initial_time = scene.sim.data.time
        first_true = None
        max_error = time_error = 0.
        predicate_sequence = []
        for i, row in enumerate(controls,1):
            assert row["step"] == i and first_true is None
            scene.step(row["applied"])
            assert scene.steps==i and scene.success == row["success_predicate"],(seat,i)
            difference = np.max(np.abs(scene.state().astype(float)-row["state"]))
            max_error = max(max_error,float(difference))
            time_error = max(time_error,abs(scene.sim.data.time-initial_time-i/20))
            predicate_sequence.append(scene.success)
            if scene.success:
                first_true = i
        assert max_error==0 and time_error<1e-8
        assert result["success"] == scene.success == (first_true is not None)
        emit(dict(seat=seat, controls=len(controls), success=result["success"], first_true=first_true,
                  max_state_error=max_error, max_sim_clock_error_s=time_error,
                  formal_span_s=terminal["time"]-initial["time"], initial_png_and_pixels="exact",
                  vectors="exact", trajectory_sha256=digest(source/"trajectory.jsonl"),
                  result_sha256=digest(source/"result.json")))
    finally:
        scene.close()


def p08():
    from PIL import Image
    from plant import Plant
    import mujoco as mj

    seat="p08-0-o1"
    ref=ROOT/"manip/freeze/P08-0"
    source=SEATS/seat/"private/plant/formal"
    initial=read(source/"initial.json")
    expected=read(ref/"initial.json")
    result=read(source/"result.json")
    binding=read(source/"binding.json")
    assert initial==expected
    assert binding["case_id"]=="P08-0" and binding["verified"] and not binding["mismatch"]
    assert binding["reference_initial_sha256"]==digest(ref/"initial.json")
    assert binding["first_frame_rgb_verified"] and binding["encoded_frame_sha_matches"]
    assert initial["task"]=="P08" and initial["rate_hz"]==20 and initial["physics_dt"]==.001
    assert initial["prewarm_steps"]==10 and initial["initial_delivery"] is False
    dest=OUT/"p08-replayed-plant"
    sim=Plant(initial["row"],dest,capture=True)
    matches={}
    try:
        assert sim.model.opt.timestep == .001 and sim.substeps == 50
        for name in ("model.xml","reset.npz","prewarmed.npz"):
            key={"model.xml":"scene_xml_sha256","reset.npz":"reset_sha256","prewarmed.npz":"prewarm_sha256"}[name]
            assert digest(source/name)==digest(ref/name)==digest(dest/name)==initial[key]
            if name.endswith(".npz"):
                assert matches_arrays(source/name,dest/name)
        for name in CAMERAS:
            x=f"first-{name}.png"
            assert digest(source/x)==digest(ref/x)==digest(dest/x)==initial["first_frame_sha256"][name]
            with Image.open(source/x) as a, Image.open(dest/x) as b:
                assert np.array_equal(np.asarray(a),np.asarray(b))
            matches[name]=digest(source/x)
        reference=lines(source/"trajectory.jsonl")
        assert [x["step"] for x in reference]==list(range(len(reference)))
        assert reference[0]["qpos"]==sim.data.qpos.tolist()
        assert reference[0]["ctrl"]==sim.data.ctrl.tolist()
        assert len(reference)-1==result["steps"]<=sim.spec["steps"]
        score0, detail0=sim.physical_score()
        assert score0 is False and json.loads(json.dumps(detail0))==reference[0]["scoring"]
        max_error=time_error=0.
        first_true=first_stable=None
        start_time=sim.data.time
        for i, rec in enumerate(reference[1:],1):
            sim.step(rec["ctrl"])
            physical, details=sim.physical_score()
            assert sim.tick==i and physical==rec["physical"] and json.loads(json.dumps(details))==rec["scoring"], i
            assert sim.stable==rec["stable_steps"], i
            max_error=max(max_error,float(np.max(np.abs(sim.data.qpos-rec["qpos"]))))
            time_error=max(time_error,abs(sim.data.time-start_time-i/20))
            if physical and first_true is None:
                first_true=i
            if sim.stable>=20 and first_stable is None:
                first_stable=i
        sim.finish(result["reason"])
        assert max_error==0 and time_error<1e-8
        assert read(dest/"result.json")==result
        emit(dict(seat=seat,controls=result["steps"],success=result["success"],first_true=first_true,
                  first_stable=first_stable,terminal_stable=result["stable_steps"],last_checks=result["last_checks"],
                  max_state_error=max_error,max_sim_clock_error_s=time_error,vectors="exact",
                  initial_png_and_pixels=matches, trajectory_sha256=digest(source/"trajectory.jsonl"),
                  result_sha256=digest(source/"result.json")))
    finally:
        sim.close()


if __name__ == "__main__":
    t=time.monotonic()
    for s in PANDA if sys.argv[1]=="panda" else (None,):
        panda(s) if s else p08()
    r=resource.getrusage(resource.RUSAGE_SELF)
    emit(dict(host=platform.node(),wall_s=time.monotonic()-t,cpu_user_s=r.ru_utime,
              cpu_system_s=r.ru_stime,peak_rss_kib=r.ru_maxrss,mode=sys.argv[1]))
