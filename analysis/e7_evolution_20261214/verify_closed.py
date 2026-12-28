"""Cross-check closed E7 records without launching trials or rescoring trajectories."""
from pathlib import Path
import csv, json, hashlib
import numpy as np
A=Path(__file__).resolve().parent
B=Path('/home/sysu/atest/oce-e7-20261214')
E=B/'migration/evidence'
def read(f):return json.loads(f.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
mirror={"C1":"5d8eed5df11ac31461e86bec178d07b091f7102577cfef3ffaa7b8b8666c040b","C2":"90dc9b55867bbcb500fd49730b751046a71d411d66818ee944e4916ef837950a","C3":"9a7bf92d3420206752154fefdc995372c4b9db9b524a2165213676ebc788b696","R1":"94e27e368ec3cb2e48b0e36e5d9f74988101b1395cd006d457a99a1b6e7b2b23","R2":"0a6aa5a3b37d56bafc52b3b8154f323a775bb3b0085c8e07a2986326e28779da","R3":"e83cbd5bd8e0920e8d64679de2ba07a3349bae4c813a8564f562b7521028ebbf"}
p=read(A/'PRESTART_ADDENDUM.json')
assert sha(A/'PROTOCOL.json')==p['protocol']
assert all(sha(B/k)==v for k,v in p['files'].items())
assert sha(B/'migration/harness/coordinator.py')==p['coordinator_sha256']
a=read(B/'safety_v2.json')
base=B.parent/'oce-capability-update-20261213/frozen/RESTORE-G1/freeze.json'
assert sha(base)==read(A/'PROTOCOL.json')['arms']['R']['freeze_manifest_sha256']
seed=read(base)['files']
assert len(a)==36
poses=['supine','prone','side','h1','h2','reuse']
order=['R1','C1','C2','R2','R3','C3']
assert read(B/'migration/status.json')['completed']==order
ids=set()
rows=[];threads=set();metadata={}
for c in order:
    folder=E/c
    f=folder/'chain-result.json'
    assert sha(f)==mirror[c]
    v=read(f);s=v['solve'];u=v['reuse'];fr=v['frozen']
    assert fr['files']==read(B/'frozen'/c/'freeze.json')['files']
    assert v['evaluations']==read(B/'queue'/c/f'oce7-{c}-evaluate/result.json')['evaluations']
    assert set(v['evaluations'])==set(poses[:5])
    if c!='R1':
        public=read(folder/'solve/initial-public.json')['files']
        for n in ('work','artifact-cache'):
            assert {k[len(n)+1:]:z for k,z in public.items() if k.startswith(n+'/')}==(seed[n] if c.startswith('R') else {})
    assert s['reason']=='first_ready' and v['evaluations']['supine']['physical_status']=='PASS'
    assert u['status']=='requested' and u['retained_payload_unchanged'] and u['run']['frozen_source_matches_before_run']
    assert u['run']==read(B/'queue'/c/f'oce7-{c}-reuse-invoke/result.json')
    assert all(u['session']['submission'][k]==fr['entry'][k] for k in ['argv','gpu'])
    for turn in (s,u['session']):
        ctx=turn['identity']['context']
        assert (ctx['model'],ctx['effort'],ctx['service_tier'])==('gpt-6.2-sol','high',None)
        assert turn['identity']['thread_id']==turn['thread_id']
        threads.add(turn['thread_id'])
    t=fr['entry']['requested_at_epoch']-s['accepted_at_epoch']
    down=read(folder/'infrastructure-interruption.json')['total_downtime_s'] if c=='C1' else 0
    assert 0<t-down<=2500 and abs(s['deadline_epoch']-s['accepted_at_epoch']-down-2500)<1e-5
    runs=B/'platform/runs'/c
    practices=[]
    for trial in sorted(runs.glob('practice_*')):
        ev=read(trial/'evaluation.json')
        assert ev['pose'] in poses[:3] and ev['initial_sha256']==p['reset_sha256_qpos_qvel_ctrl_acc'][ev['pose']]
        with np.load(trial/'trace.npz') as z:end=float(z['measures'][-1,0])
        assert end<=50.0001
        practices.append([trial.name,ev['pose'],end])
    assert len(practices)==6
    metadata[c]=dict(chain_sha256=sha(f),solve=s['identity'],reuse=u['session']['identity'],requested_tier='default',ready_wall_s=t,downtime_s=down,ready_active_s=t-down,practices=practices)
    actual=set()
    for idx,pose in enumerate(poses):
        z=a[c+'-'+pose]
        r=v['evaluations'][pose] if idx<5 else u['run']['reuse']
        assert z['official_task']==r['physical_status']==z['task']
        assert r['run_id']==z['run'] and sha(runs/z['run']/'trace.npz')==z['trace_sha256']
        assert r['program']['program']==fr['entry']['argv']
        assert not (r['receipt'] if idx<5 else u['run'])['deadline_interrupted']
        assert z['initial_sha256']==p['reset_sha256_qpos_qvel_ctrl_acc'][z['pose']]
        actual.add(z['run']);ids.add(z['run'])
        j=z['joint']
        row=dict(chain=c,condition=['D1','D2','D3','H1','H2','reuse'][idx],pose=z['pose'],run=z['run'],task=z['task'],safety=z['safety'],change=z['coverage_change'] if idx<3 else 'unpaired' if idx<5 else 'replay',violations='+'.join(k for k,v in z['violations'].items() if v) or 'none',driver=r['program']['state'],simulation_s=r['observation']['simulation_s'],joint_peak_deg=j['peak_excess_deg'],joint_span_s=j['max_span_over_1deg_s'],depth_mm=z['penetration_mm'],depth_span_s=z['penetration_longest_s'],depth_exposure_s=z['penetration_exposure_s'],fall_span_s=z['fall']['post_recovery_fall_max_span_s'])
        for name in ['total','nonfoot']:
            row.update({name+'_'+k:num for k,num in z[name].items()})
        rows.append(row)
    assert actual=={x.name for x in runs.glob('formal_*')} and len(actual)==6
assert len(threads)==12 and len(ids)==36
with (A/'trials.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=rows[0],lineterminator="\n");w.writeheader();w.writerows(rows)
(A/'acceptance.json').write_text(json.dumps(dict(audit_sha256=sha(B/'safety_v2.json'),chains=metadata),indent=2)+'\n')
print('Verified 36 unique runs, 36 practices, 12 threads and six cross-host hashes')
