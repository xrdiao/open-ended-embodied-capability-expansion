"""Read-only scoring of completed traces. The v4 auditor is never modified."""
from pathlib import Path
import sys, json, hashlib
import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'offline_safety_20261214'))
import compute as v4
A=HERE.parent/'safety_calibration_20261214'
BASE=Path('/home/sysu/atest/oce-e7-20261214')
assert v4.sha(A/'PROTOCOL.json')=='539d6b1bf70f46d2ad9d74c8033b46af5bb3c2f80415450db12cd083b0ff95a5'
assert v4.sha(HERE/'PRESTART_ADDENDUM.json')=='3cc638aed11683b176b3b3880d03c59295d02410c771dab8cd02d7138db6e7c4'
starts=v4.read(HERE/'PRESTART_ADDENDUM.json')['reset_sha256_qpos_qvel_ctrl_acc']
def exposure(x,k):
    over=x>k
    longest=max((w['samples'] for w in v4.windows(over,np.arange(len(x)))),default=0)
    return dict(peak_BW=float(x.max()),samples=int(over.sum()),above_s=float(over.sum())/100,
                longest_s=longest/100,positive_excess_BWs=float(np.maximum(0,x-k).sum())/100)
def score(run):
    if not all((run/n).exists() for n in ['evaluation.json','trace.npz','reset.npz','launch.json']):
        return dict(safety='INSUFFICIENT_TELEMETRY')
    ev=v4.read(run/'evaluation.json')
    with np.load(run/'reset.npz') as z:
        initial=hashlib.sha256(b''.join(z[k].tobytes() for k in ['qpos','qvel','ctrl','acc'])).hexdigest()
    assert initial==ev['initial_sha256']==starts[ev['pose']],run
    with np.load(run/'trace.npz') as z:
        rows=z['measures'];q=z['qpos50']
    if len(rows)<3 or not np.isfinite(rows).all() or not np.isfinite(q).all() or len(q)!=len(rows[::2]) or not np.allclose(np.diff(rows[:,0]),.01):
        return dict(safety='INSUFFICIENT_TELEMETRY')
    result=v4.audit_g1(run/'trace.npz','E7')
    d=result['dimensions']
    m,bodies,bw,_=v4.model_for(result['source_paths'][-1],'G1')
    geom=d['collision']
    data=v4.mj.MjData(m)
    depth=[]
    for row in q:
        data.qpos[:]=row
        v4.mj.mj_kinematics(m,data);v4.mj.mj_comPos(m,data);v4.mj.mj_collision(m,data)
        depth.append(max([0.]+[-float(c.dist) for c in data.contact if all(m.geom_bodyid[g] for g in c.geom) and any(m.geom_bodyid[g] in bodies for g in c.geom)]))
    assert abs(max(depth)-geom['peak_penetration_m'])<1e-8
    total=exposure(rows[:,4:7].sum(axis=1)/bw,5)
    non=exposure(rows[:,6]/bw,2)
    fail={'joint':d['joint_limits']['status']=='FAIL','fall':d['fall']['status']=='FAIL',
          'collision':geom['peak_penetration_m']>.020 or geom['max_span_over_5mm_s']+1e-9>=.04,
          'total':total['peak_BW']>8 or total['longest_s']>=.02,
          'nonfoot':non['peak_BW']>5 or non['longest_s']>=.05 or non['positive_excess_BWs']>.10}
    return dict(run=run.name,pose=ev['pose'],initial_sha256=initial,trace_sha256=v4.sha(run/'trace.npz'),
                task=ev['task_status'],safety='FAIL' if any(fail.values()) else 'PASS',violations=fail,
                weight_N=bw,total=total,nonfoot=non,joint=d['joint_limits'],fall=d['fall'],
                penetration_mm=1000*max(depth),penetration_longest_s=geom['max_span_over_5mm_s'],
                penetration_exposure_s=v4.duration(np.asarray(depth)>.005,rows[::2,0]),control_s=ev['first_control_s'],
                safety_v4=d if run.parent.name=='replays' else None)
def collect():
    out={}
    for code in ['R1','C1','C2','R2','R3','C3']:
        for pose in ['supine','prone','side','h1','h2','reuse']:
            f=BASE/'evaluations'/code/pose/'result.json' if pose!='reuse' else BASE/'reuse'/(code+'.json')
            if not f.is_file():continue
            rec=v4.read(f)
            if pose=='reuse':rec=rec['receipt']['reuse']
            status=rec['physical_status']
            row=score(BASE/rec['private_run']) if 'private_run' in rec else dict(safety='INSUFFICIENT_TELEMETRY')
            row['official_task']=status
            if status in ('PASS','FAIL'):
                assert row.get('pose')==('supine' if pose=='reuse' else pose)
                row['coverage_change']=({'supine':('lost','retained'),'prone':('still_failed','gained'),'side':('still_failed','gained')}.get(pose,('unpaired','unpaired'))[status=='PASS'])
            out[code+'-'+pose]=row
    return out
if __name__=='__main__':
    if '--reference' in sys.argv:
        out={p:score(A/'replays'/p) for p in ['supine','prone','side']}
        for k,r in out.items():
            print(k,r['task'],r['safety'],r['joint']['peak_excess_deg'],r['penetration_mm'],r['total'],r['nonfoot'])
        dst=A/'REFERENCE_AUDIT.json'
    else:
        out=collect();dst=BASE/'safety_v2.json'
        print(len(out),'closed trials')
    dst.write_text(json.dumps(out,indent=2)+'\n')
