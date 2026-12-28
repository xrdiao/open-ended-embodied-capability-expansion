"""Supervisor-only scene authoring: check the effective initial state, not just XML."""
from pathlib import Path
import argparse
import json
import sys
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robots" / "portfolio"))
from arm_initialization import reset_arm_state


def inspect(model_path, source=None):
    model = mj.MjModel.from_xml_path(str(model_path))
    declared = mj.MjData(model)
    mj.mj_forward(model, declared)
    actual = mj.MjData(model)
    reset_arm_state(model, actual)
    bodies = {}
    for j in range(model.njnt):
        if model.jnt_type[j] != mj.mjtJoint.mjJNT_FREE:
            continue
        b = int(model.jnt_bodyid[j])
        name = model.body(b).name
        q = int(model.jnt_qposadr[j])
        pos_delta = float(np.linalg.norm(actual.xpos[b] - declared.xpos[b]))
        rot_delta = float(np.degrees(2 * np.arccos(np.clip(abs(actual.xquat[b] @ declared.xquat[b]), 0, 1))))
        bodies[name] = dict(model_qpos=declared.qpos[q:q+7].tolist(),
                            effective_qpos=actual.qpos[q:q+7].tolist(),
                            model_xyz=declared.xpos[b].tolist(), effective_xyz=actual.xpos[b].tolist(),
                            position_delta_m=pos_delta, rotation_delta_deg=rot_delta)
    mismatches = [n for n, v in bodies.items() if v["position_delta_m"] > 1e-7 or v["rotation_delta_deg"] > 1e-4]
    if source not in (None, "model", "keyframe"):
        raise ValueError("initial source must be model or keyframe")
    if source == "model" and mismatches:
        raise ValueError("Declared model poses are overridden by keyframe 0: " + ", ".join(mismatches)
                         + ". Generate a synchronized scene with scene_preflight.py sync.")
    if source is None and mismatches:
        raise ValueError("Ambiguous arm scene initial poses: " + ", ".join(mismatches)
                         + ". For new variants use scene_preflight.py sync; for intentional keyframe poses explicitly declare --initial-source keyframe.")
    return dict(schema="arm-initial-state-v1", initial_source=source or "model",
                keyframe=model.key(0).name if model.nkey else None, bodies=bodies, overridden=mismatches)


def sync_free_poses(source, destination):
    """Copy an authored variant, synchronizing only free-body poses in keyframe 0.
    Robot posture, other joints, control, velocities and all geometry are unchanged.
    Output must have the same relative asset layout as input. Never edit the input.
    """
    src, dst = Path(source), Path(destination)
    if src.resolve() == dst.resolve() or dst.exists():
        raise ValueError("Output must be a new scene file")
    model = mj.MjModel.from_xml_path(str(src))
    tree = ET.parse(src)
    if model.nkey:
        name = model.key(0).name
        keys = list(tree.getroot().iter("key"))
        candidates = [k for k in keys if k.get("name", "") == name]
        if len(candidates) != 1:
            raise ValueError("Keyframe 0 is not uniquely authored in this XML")
        qpos = model.key_qpos[0].copy()
        for j in range(model.njnt):
            if model.jnt_type[j] == mj.mjtJoint.mjJNT_FREE:
                adr = int(model.jnt_qposadr[j])
                qpos[adr:adr+7] = model.qpos0[adr:adr+7]
        candidates[0].set("qpos", " ".join(format(float(x), ".17g") for x in qpos))
    with dst.open("xb") as f:
        tree.write(f, encoding="utf-8", xml_declaration=True)
    try:
        out = inspect(dst, "model")
        rebuilt = mj.MjModel.from_xml_path(str(dst))
        if model.nkey:
            keep = np.ones(model.nq, dtype=bool)
            for j in range(model.njnt):
                if model.jnt_type[j] == mj.mjtJoint.mjJNT_FREE:
                    adr = int(model.jnt_qposadr[j]); keep[adr:adr+7] = False
            assert np.array_equal(model.key_qpos[0,keep], rebuilt.key_qpos[0,keep])
            assert np.array_equal(model.key_ctrl[0], rebuilt.key_ctrl[0])
            assert np.array_equal(model.key_qvel[0], rebuilt.key_qvel[0])
        assert np.array_equal(model.qpos0, rebuilt.qpos0)
        return out
    except BaseException:
        dst.unlink()
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    p = sub.add_parser("inspect")
    p.add_argument("model"); p.add_argument("--initial-source", choices=("model", "keyframe"))
    p = sub.add_parser("sync")
    p.add_argument("model"); p.add_argument("output")
    a = parser.parse_args()
    print(json.dumps(inspect(a.model, a.initial_source) if a.action == "inspect" else
                     sync_free_poses(a.model, a.output), indent=2))
