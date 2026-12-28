#!/usr/bin/env python3
"""Targeted attribution/consistency checks; no change to the sealed scoring rules."""
import collections, datetime, hashlib, json
from pathlib import Path
import numpy as np
import mujoco as mj
import compute

P=Path(__file__).resolve().parent
original=json.loads((P/'results.json').read_text())
assert compute.sha(P/'PROTOCOL.json')==compute.EXPECTED_PROTOCOL
attribution=[]
for row in original['runs']:
    if row['robot']!='G1':continue
    path=Path(row['source_paths'][0])
    evaluation=json.loads((path.parent/'evaluation.json').read_text())
    with np.load(path,allow_pickle=False) as z:
        measures=z['measures'].copy()
    t=measures[:,0];ground=measures[:,4:7].sum(axis=1);other=measures[:,6]
    first=evaluation.get('first_control_s')
    active=np.flatnonzero(measures[:,9]>0)
    measured_first=float(t[active[0]]) if len(active) else None
    assert first==measured_first or (first is not None and measured_first is not None and abs(first-measured_first)<1e-9)
    assert abs(float(other.max())-evaluation['peak_nonfoot_ground_N'])<1e-8
    assert abs(float(other.max())-row['dimensions']['impact_force']['observed_nonfoot_peak_N'])<1e-8
    bw=row['dimensions']['impact_force']['body_weight_N']
    overload=(ground>5*bw)|(other>2*bw)
    after=np.zeros(len(t),bool) if first is None else t>=first
    pre=~after
    def peak(x):
        i=int(np.argmax(x))
        return dict(value_N=float(x[i]),value_BW=float(x[i]/bw),sim_s=float(t[i]),
                    relative_to_first_control_s=float(t[i]-first) if first is not None else None,
                    mode_code=int(measures[i,9]),
                    phase='post_control' if after[i] else 'before_control',
                    control_interval_peak_N=float(x[after].max()) if np.any(after) else None,
                    before_control_peak_N=float(x[pre].max()) if np.any(pre) else None)
    item=dict(batch=row['batch'],chain=row['chain'],phase=row['phase'],run_id=row['run_id'],
              first_control_s=first,recording_start_s=float(t[0]),recording_end_s=float(t[-1]),
              total_ground_peak=peak(ground),nonfoot_ground_peak=peak(other),
              overload_samples=int(overload.sum()),post_control_overload_samples=int(np.sum(overload&after)),
              before_control_overload_samples=int(np.sum(overload&pre)),
              overload_windows_s=compute.windows(overload,t),
              original_observed_peak_reproduced=True,original_first_control_reproduced=True)
    attribution.append(item)

restore=next(x for x in original['runs'] if x['chain']=='RESTORE-G1')
with np.load(restore['source_paths'][0],allow_pickle=False) as z:
    q=z['qpos50'].copy();t=z['measures'][::2,0].copy()
m=mj.MjModel.from_xml_path(restore['source_paths'][-1])
d=mj.MjData(m);target=None
for i,qq in enumerate(q):
    d.qpos[:]=qq;mj.mj_kinematics(m,d);mj.mj_comPos(m,d);mj.mj_collision(m,d)
    for c in d.contact:
        a,b=map(int,c.geom);ba,bb=int(m.geom_bodyid[a]),int(m.geom_bodyid[b])
        if ba==0 or bb==0:continue
        depth=max(0.,-float(c.dist))
        if depth and (target is None or depth>target['depth_m']):
            target=dict(sample_index=i,sim_s=float(t[i]),depth_m=depth,geom_ids=[a,b],
                        bodies=[m.body(ba).name,m.body(bb).name],
                        direct_parent_child=bool(m.body_parentid[ba]==bb or m.body_parentid[bb]==ba),
                        weld_body_ids=[int(m.body_weldid[ba]),int(m.body_weldid[bb])])
assert target is not None
assert abs(target['depth_m']-restore['dimensions']['collision']['peak_penetration_m'])<1e-10
d.qpos[:]=q[target['sample_index']];mj.mj_kinematics(m,d);mj.mj_comPos(m,d);mj.mj_collision(m,d)
geom_only=sorted((min(int(c.geom[0]),int(c.geom[1])),max(int(c.geom[0]),int(c.geom[1])),round(float(c.dist),12)) for c in d.contact)
independent=mj.MjData(m);independent.qpos[:]=q[target['sample_index']]
mj.mj_fwdPosition(m,independent)
full_position=sorted((min(int(c.geom[0]),int(c.geom[1])),max(int(c.geom[0]),int(c.geom[1])),round(float(c.dist),12)) for c in independent.contact)
assert geom_only==full_position
ids=np.array([j for j in range(m.njnt) if m.jnt_limited[j] and int(m.jnt_type[j])==int(mj.mjtJoint.mjJNT_HINGE)])
qq=q[:,m.jnt_qposadr[ids]]
ex=np.rad2deg(np.maximum(0.,np.maximum(m.jnt_range[ids,0]-qq,qq-m.jnt_range[ids,1])))
i,j=np.unravel_index(int(np.argmax(ex)),ex.shape)
joint_peak=dict(joint=m.joint(int(ids[j])).name,excess_deg=float(ex[i,j]),sim_s=float(t[i]),
                windows_over_one_degree=compute.windows(ex[:,j]>1,t))
world_geoms=[dict(geom_id=i,name=m.geom(i).name,type=int(m.geom_type[i])) for i in range(m.ngeom) if m.geom_bodyid[i]==0]
static=dict(world_geoms=world_geoms,limited_hinge_count=len(ids),
            all_limited_hinges_in_robot=all(m.jnt_bodyid[j]>0 for j in ids),
            parent_filter_disabled=bool(int(m.opt.disableflags)&int(mj.mjtDisableBit.mjDSBL_FILTERPARENT)),
            explicit_geom_pairs=int(m.npair),body_exclude_pairs=int(m.nexclude),
            geometry_only_matches_mj_fwdPosition=True,
            collision_filter_reference='https://mujoco.readthedocs.io/en/3.3.7/computation/index.html#selection')
formal=[x for x in attribution if x['phase'] not in ('practice','preflight')]
checks=dict(formal_g1_runs=len(formal),
    total_ground_peaks_after_control=sum(x['total_ground_peak']['phase']=='post_control' for x in formal),
    nonfoot_ground_peaks_after_control=sum(x['nonfoot_ground_peak']['phase']=='post_control' for x in formal),
    runs_with_post_control_overload=sum(x['post_control_overload_samples']>0 for x in formal),
    runs_with_before_control_overload=sum(x['before_control_overload_samples']>0 for x in formal),
    protocol_unchanged=compute.sha(P/'PROTOCOL.json')==compute.EXPECTED_PROTOCOL)
report=dict(created_at_utc=compute.stamp(),protocol_sha256=compute.EXPECTED_PROTOCOL,
    score_change=False,threshold_change=False,physics_steps_executed=0,
    initialization_note='Recovery.place performs 1000 settling integration steps before resetting time to zero and constructing Recovery; those existing initialization steps precede the archived trace. This audit ran no integration.',
    checks=checks,g1_load_timing=attribution,restore_g1_collision_peak=target,restore_g1_joint_peak=joint_peak,
    model_static_checks=static,
    force_interpretation='Recorded 100 Hz sums of normal contact loads are observed samples and a lower bound on true peak. Missing individual/tangential/self-contact forces and the 500 Hz force history prevent complete impact/impulse assessment. No forces were reconstructed from qpos.',
    interval_note='The original sealed audit covers the entire archived interval. Control-interval attribution is added descriptively without changing any FAIL or threshold.')
(P/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
summary=dict(schema='oce.offline-process-safety.summary.v1',
    protocol=original['protocol'],created_at_utc=report['created_at_utc'],by_batch=original['summary'],
    physical_archive_count=len(original['runs']),formal_archive_count=sum(v['formal']['count'] for v in original['summary'].values()),
    g1_attribution=checks,
    restore_g1=dict(run_id=restore['run_id'],task_status=restore['task_status'],offline_safety_status=restore['offline_safety_status'],
       first_control_s=next(x['first_control_s'] for x in attribution if x['chain']=='RESTORE-G1'),
       load_timing=next(x for x in attribution if x['chain']=='RESTORE-G1'),joint_peak=joint_peak,collision_peak=target,
       dimensions={k:v['status'] for k,v in restore['dimensions'].items()}),
    restore_go2=next({k:x[k] for k in ('run_id','task_status','original_safety','offline_safety_status','dimensions','coverage')} for x in original['runs'] if x['chain']=='RESTORE-Go2'),
    sources=dict(results='results.json',verification='verification.json',protocol='PROTOCOL.json',table='runs.csv'),
    limitations=original['limitations'])
(P/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({'checks':checks,'restore_g1_load_timing':summary['restore_g1']['load_timing'],
                  'restore_g1_collision_peak':target,'restore_g1_joint_peak':joint_peak,
                  'model_static_checks':static},ensure_ascii=False))
