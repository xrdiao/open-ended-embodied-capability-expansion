#!/usr/bin/env python3
"""Manual/scripted grasp sanity check for the three storage initial states.

For each frozen state (state0/1/2) and each of the seven objects, move a fresh
arm to a top-down or tilted pinch above the *ground-truth* object pose, close,
lift, and report whether the object rises with the gripper.  This is a scene
preflight, not an agent seat and not a formal evaluation.
"""
import json, math, os, shutil, tempfile, time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
import mujoco as mj

from storage_env import StorageEnv

ROOT = Path('/home/sysu/atest/franka_agent_trial')
SCENE = ROOT / 'scenes' / 'panda_storage_tidy_001'
DOWN = R.from_rotvec([math.pi / math.sqrt(2), math.pi / math.sqrt(2), 0.0])


def quat(Rm):
    q = Rm.as_quat()
    return np.array([q[3], q[0], q[1], q[2]])


def move(env, xyz, rot, grip=-1.0, max_iter=45, tol=.004, atol=.06):
    xyz = np.asarray(xyz, float)
    for _ in range(max_iter):
        s = env.state()
        p = s[:3]
        cur = R.from_rotvec(s[3:6])
        dp = xyz - p
        dr = (rot * cur.inv()).as_rotvec()
        if np.linalg.norm(dp) < tol and np.linalg.norm(dr) < atol:
            return True, int(env.rejected_actions)
        a = np.r_[np.clip(dp / .05, -1, 1), np.clip(dr / .5, -1, 1), grip]
        env.step(a, render=False)
    return False, int(env.rejected_actions)


def body_top(env, name):
    b = env.obs.ids[name]
    top = -1e9
    for g in range(env.m.ngeom):
        if int(env.m.geom_bodyid[g]) != b:
            continue
        t = int(env.m.geom_type[g]); sz = env.m.geom_size[g]; p = env.d.geom_xpos[g]
        if t == int(mj.mjtGeom.mjGEOM_BOX):
            top = max(top, p[2] + sz[2])
        elif t == int(mj.mjtGeom.mjGEOM_CYLINDER):
            top = max(top, p[2] + sz[1])
    return top


def try_grasp(state, name, yaw_deg, zhand, tilt_deg=0.0, offset=(0., 0.)):
    """One fresh-scene attempt with a top-down or tilted pinch."""
    rec = Path(tempfile.mkdtemp(prefix='grasp_'))
    env = StorageEnv(SCENE / f'model_state{state}.xml', SCENE / 'evaluation.json', rec, budget=36000, render_size=256)
    try:
        b = env.obs.ids[name]
        p0 = env.d.xpos[b].astype(float).copy()
        top = body_top(env, name)
        xy = p0[:2] + np.array(offset)
        rot = R.from_euler('z', math.radians(yaw_deg)) * DOWN
        if tilt_deg:
            rot = R.from_euler('y', math.radians(tilt_deg)) * rot
        ok1, r1 = move(env, [xy[0], xy[1], .27], rot, grip=-1.0)
        ok2, r2 = move(env, [xy[0], xy[1], zhand], rot, grip=-1.0)
        if not (ok1 and ok2):
            return False, {'stage': 'reach', 'rejected': r2, 'hand': env.state()[:3].round(4).tolist()}
        for _ in range(9):
            env.step(np.r_[0, 0, 0, 0, 0, 0, 1.0], render=False)
        for _ in range(9):
            env.step(np.r_[0, 0, 0, 0, 0, 0, 1.0], render=False)
        zlow = float(env.d.xpos[b][2])
        # lift 8 cm
        ok3, r3 = move(env, [xy[0], xy[1], min(.32, zhand + .09)], rot, grip=1.0, max_iter=35)
        zhigh = float(env.d.xpos[b][2])
        lifted = zhigh - p0[2]
        return (lifted > .034), {'stage': 'lift', 'z0': round(float(p0[2]), 4), 'zlow': round(zlow, 4),
                                 'zhigh': round(zhigh, 4), 'lifted': round(lifted, 4), 'rejected': r3,
                                 'hand': env.state()[:3].round(4).tolist()}
    finally:
        env.close()
        shutil.rmtree(rec, ignore_errors=True)


def main():
    states = [0, 1, 2]
    names = ['item_01', 'item_02', 'item_03', 'item_04', 'item_05', 'item_06', 'item_07']
    # try yaw and hand-z grid; keep first success per object/state
    results = []
    for st in states:
        for name in names:
            # determine object top/center quickly from a throwaway env
            rec = Path(tempfile.mkdtemp(prefix='probe_'))
            env = StorageEnv(SCENE / f'model_state{st}.xml', SCENE / 'evaluation.json', rec, budget=36000, render_size=256)
            p = env.d.xpos[env.obs.ids[name]].astype(float).copy()
            top = body_top(env, name)
            env.close(); shutil.rmtree(rec, ignore_errors=True)
            # hand-z near object top + 6-8 cm; try a few
            zs = [round(float(top + dz), 3) for dz in (.065, .075, .085, .055, .095)]
            attempts = []
            best = None
            for tilt in (0.0,):
                for yaw in (0.0, 90.0, 45.0, 135.0):
                    for zh in zs:
                        ok, info = try_grasp(st, name, yaw, zh, tilt)
                        attempts.append({'yaw': yaw, 'z': zh, 'tilt': tilt, 'ok': ok, **info})
                        if ok:
                            best = attempts[-1]
                            break
                    if best: break
                if best: break
            results.append({'state': st, 'item': name, 'initial_xyz': p.round(4).tolist(),
                            'top_z': round(float(top), 4), 'graspable': bool(best), 'best': best,
                            'attempts': len(attempts)})
            print(json.dumps(results[-1]), flush=True)
    out = Path('/home/sysu/atest/oce-paper-20261212/manual_grasp_results.json')
    out.write_text(json.dumps(results, indent=2))
    print('WROTE', out)


if __name__ == '__main__':
    main()
