#!/usr/bin/env python3
"""Build and validate five reachable layouts for the existing OCE storage task."""

import hashlib
import json
import math
import re
import shutil
import sys
from pathlib import Path

REPO = Path('/home/sysu/atest/franka_agent_trial')
BASE = REPO / 'scenes' / 'panda_storage_002' / 'model.xml'
BASE_EVAL = REPO / 'scenes' / 'panda_storage_002' / 'evaluation.json'
OUT = REPO / 'scenes' / 'panda_storage_tidy_v2'
CENTER = (0.4, 0.0)
ROTATIONS = {'state0': 0.0, 'state1': 20.0, 'state2': -20.0, 'state3': -10.0, 'state4': 40.0}


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]


def yaw_quat(deg):
    a = math.radians(deg) / 2.0
    return [math.cos(a), 0.0, 0.0, math.sin(a)]


def transform_model(text, deg):
    theta = math.radians(deg)
    c, s = math.cos(theta), math.sin(theta)

    def repl(match):
        name, pos_text, quat_text = match.group(1), match.group(2), match.group(3)
        x, y, z = [float(v) for v in pos_text.split()]
        if name == 'item_04': x,y = .43,-.062
        if name == 'item_03': x,y = .645,.072
        dx, dy = x - CENTER[0], y - CENTER[1]
        nx = CENTER[0] + c * dx - s * dy
        ny = CENTER[1] + s * dx + c * dy
        q = [float(v) for v in quat_text.split()]
        nq = qmul(yaw_quat(deg), q)
        return '<body name="%s" pos="%.12g %.12g %.12g" quat="%.12g %.12g %.12g %.12g">' % (
            name, nx, ny, z, nq[0], nq[1], nq[2], nq[3])

    pattern = re.compile(r'<body name="(item_\w+)" pos="([^"]+)" quat="([^"]+)">')
    new_text, count = pattern.subn(repl, text)
    if count != 7:
        raise SystemExit('expected 7 item bodies, replaced %d' % count)
    return new_text


def geom_aabb_world(m, d, body_id):
    import numpy as np
    import mujoco as mj
    lows, highs = [], []
    for g in range(m.ngeom):
        if int(m.geom_bodyid[g]) != body_id or not (m.geom_contype[g] or m.geom_conaffinity[g]):
            continue
        R = d.geom_xmat[g].reshape(3, 3)
        s = m.geom_size[g]
        t = int(m.geom_type[g])
        p = d.geom_xpos[g]
        if t == int(mj.mjtGeom.mjGEOM_BOX):
            e = np.abs(R) @ s
        elif t == int(mj.mjtGeom.mjGEOM_CYLINDER):
            e = s[0] * np.sqrt(np.maximum(0, 1 - R[:, 2] ** 2)) + s[1] * np.abs(R[:, 2])
        else:
            raise ValueError('unhandled geometry type')
        lows.append(p - e)
        highs.append(p + e)
    return np.min(lows, axis=0), np.max(highs, axis=0)


def geom_aabb_box(m, d, body_id, box):
    import numpy as np
    import mujoco as mj
    yaw = float(box.get('yaw_rad', 0.0))
    c, s = np.cos(yaw), np.sin(yaw)
    W = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
    origin = np.array([*box['center'], 0.0])
    lows, highs = [], []
    for g in range(m.ngeom):
        if int(m.geom_bodyid[g]) != body_id or not (m.geom_contype[g] or m.geom_conaffinity[g]):
            continue
        R = W @ d.geom_xmat[g].reshape(3, 3)
        s = m.geom_size[g]
        t = int(m.geom_type[g])
        p = origin + W @ (d.geom_xpos[g] - origin)
        if t == int(mj.mjtGeom.mjGEOM_BOX):
            e = np.abs(R) @ s
        elif t == int(mj.mjtGeom.mjGEOM_CYLINDER):
            e = s[0] * np.sqrt(np.maximum(0, 1 - R[:, 2] ** 2)) + s[1] * np.abs(R[:, 2])
        else:
            raise ValueError('unhandled geometry type')
        lows.append(p - e)
        highs.append(p + e)
    return np.min(lows, axis=0), np.max(highs, axis=0)


def validate(model_path, eval_path):
    import numpy as np
    import mujoco
    sys.path.insert(0, str(REPO / 'infrastructure'))
    from panda_observation import TidyObservation

    meta = json.loads(eval_path.read_text())
    m = mujoco.MjModel.from_xml_path(str(model_path))
    d = mujoco.MjData(m)
    sys.path.insert(0, str(REPO / 'robots' / 'portfolio'))
    from arm_initialization import reset_arm_state
    reset_arm_state(m, d)
    record = OUT / 'validation' / model_path.stem
    record.mkdir(parents=True, exist_ok=True)
    obs = TidyObservation(m, d, record, meta)
    initial = obs.initial
    box = meta['containers'][0]
    table = meta['table']
    item_ids = {name: m.body(name).id for name in meta['items']}
    lid_joint = m.joint(meta['lid']['joint']).id
    lid_angle = float(d.qpos[int(m.jnt_qposadr[lid_joint])])

    contacts = []
    for i in range(d.ncon):
        ct = d.contact[i]
        a, b = map(int, ct.geom)
        ab, bb = int(m.geom_bodyid[a]), int(m.geom_bodyid[b])
        an = m.body(ab).name
        bn = m.body(bb).name
        if an.startswith('item_') or bn.startswith('item_'):
            if an.startswith('packing_box') or bn.startswith('packing_box') or (an.startswith('item_') and bn.startswith('item_')):
                contacts.append([an, bn, float(ct.dist)])

    items = {}
    for name, bid in item_ids.items():
        lo_w, hi_w = geom_aabb_world(m, d, bid)
        lo_b, hi_b = geom_aabb_box(m, d, bid, box)
        row = initial['items'][name]
        on_table = bool(lo_w[0] >= table['center'][0] - table['half_size'][0] and
                        hi_w[0] <= table['center'][0] + table['half_size'][0] and
                        lo_w[1] >= table['center'][1] - table['half_size'][1] and
                        hi_w[1] <= table['center'][1] + table['half_size'][1])
        box_clearance = bool(hi_b[0] < -0.166 or lo_b[0] > 0.166 or hi_b[1] < -0.111 or lo_b[1] > 0.111 or lo_b[2] > 0.112)
        items[name] = {
            'center_m': row['center_m'],
            'container_center': row['container_center'],
            'below_table': row['below_table'],
            'within_table_aabb': on_table,
            'box_clear': box_clearance,
            'world_aabb_min': lo_w.tolist(),
            'world_aabb_max': hi_w.tolist(),
            'box_aabb_min': lo_b.tolist(),
            'box_aabb_max': hi_b.tolist(),
        }

    return {
        'model': 'scenes/panda_storage_tidy_v2/'+model_path.name,
        'model_sha256': sha256(model_path),
        'evaluation_sha256': sha256(eval_path),
        'lid_angle_rad': lid_angle,
        'initial_item_contacts_with_box_or_items': contacts,
        'items': items,
        'all_items_outside_container': all(v['container_center'] is None for v in initial['items'].values()),
        'all_items_above_table': all(not v['below_table'] for v in initial['items'].values()),
        'all_items_on_table_aabb': all(v['within_table_aabb'] for v in items.values()),
        'all_items_box_clear': all(v['box_clear'] for v in items.values()),
        'lid_open_initial': lid_angle > 1.0,
    }


def main():
    global OUT
    import tempfile
    final = OUT
    with tempfile.TemporaryDirectory(dir=final.parent) as stage:
        OUT = Path(stage)
        build()
        final.mkdir(exist_ok=True)
        for f in sorted(OUT.glob('*.xml'))+[OUT/'evaluation.json',OUT/'INITIAL_STATES.json']:
            f.replace(final/f.name)
    OUT = final

def build():
    OUT.mkdir(parents=True, exist_ok=True)
    shutil.copy2(BASE_EVAL, OUT / 'evaluation.json')
    base_text = BASE.read_text()
    states = {}
    for name, deg in ROTATIONS.items():
        path = OUT / ('model_%s.xml' % name)
        raw = OUT / ('.raw_%s.xml' % name)
        raw.write_text(transform_model(base_text, deg))
        if path.exists():
            path.unlink()
        sys.path.insert(0, str(REPO / 'infrastructure'))
        from scene_preflight import sync_free_poses
        sync_free_poses(raw, path)
        raw.unlink()
        states[name] = {
            'rotation_deg_about_table_center': deg,
            'center_xy_m': list(CENTER),
            'model': path.name,
            'model_sha256': sha256(path),
        }
    validation = {}
    for name in ROTATIONS:
        validation[name] = validate(OUT / ('model_%s.xml' % name), OUT / 'evaluation.json')
    import subprocess
    for name, v in validation.items():
        if not all(v[k] for k in ('all_items_outside_container','all_items_above_table','all_items_on_table_aabb','all_items_box_clear','lid_open_initial')) or v['initial_item_contacts_with_box_or_items']:
            raise ValueError(f'Invalid layout {name}')
    probe = REPO/'analysis/storage_reach/probe.py'
    report = subprocess.check_output([sys.executable, str(probe), str(OUT),json.dumps(list(ROTATIONS.values()))],text=True)
    checks = json.loads(report)
    if len(checks)!=7*len(states) or not all(row['ok'] for row in checks):
        raise ValueError(report)
    manifest = {
        'version':'reachable-v2', 'lift_checks':checks,
        'task': 'storage_tidy_001',
        'goal': '帮我把桌上的物品收好，并盖上收纳盒。',
        'base_scene': 'scenes/panda_storage_002/model.xml',
        'base_scene_sha256': sha256(BASE),
        'evaluation_source': 'scenes/panda_storage_002/evaluation.json',
        'evaluation_sha256': sha256(BASE_EVAL),
        'states': states,
        'validation': validation,
        'note': 'Same seven items, box, lid, and evaluation. Before rotation item_03 xy=(.645,.072), item_04 xy=(.43,-.062). Items are rigidly rotated about the table center by the stated angle; box and lid are unchanged.',
    }
    (OUT / 'INITIAL_STATES.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
