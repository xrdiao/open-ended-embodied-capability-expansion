"""Verify closed E8 receipts and export measurements, without starting the simulator."""
import json, hashlib, csv, statistics as st
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent
R=Path('/home/sysu/atest/oce-e8-20261214')
def read(p):return json.loads(p.read_text())
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def save(name,rows):
    with (D/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
def span(m):
    ss=np.flatnonzero(np.diff(np.r_[False,m,False])).reshape(-1,2)
    return max([0]+[int(b-a-1) for a,b in ss])*.02
def main():
    p=read(D/'PROTOCOL.json')
    dispatch=read(R/'migration/dispatch.json')
    assert sha(D/'PROTOCOL.json')==dispatch['protocol_sha256']
    assert sha(D/'MANIFEST.json')==dispatch['manifest_sha256']==p['manifest_sha256']
    assert sha(D.parent/'safety_calibration_20261214/PROTOCOL.json')==p['safety_sha256']
    manifest=read(D/'MANIFEST.json')
    changed=[n for n,h in manifest.items() if not (R/n).is_file() or sha(R/n)!=h]
    print('manifest',len(manifest),'differences',len(changed),changed[:6])
    assert all(read(R/'platform/cases'/f'{k}.json')==v for k,v in p['cases'].items())
    status=read(R/'migration/status.json')
    assert status['state']=='complete' and status['completed']==p['order']
    groups=read(R/'longitudinal-observations.json')
    rows={r['code']:r for g in groups.values() for r in g['tasks']}
    assert len(rows)==32 and set(rows)==set(p['order'])
    trials=[];tasks=[];threads=set();ids=set();hashes={};timing=[];prev=0
    for c in p['order']:
        r=rows[c];t=int(c[-1]);q=R/'queue'/c
        ev=R/'migration/evidence'/c
        file=ev/'chain-result.json';cr=read(file);term=cr['term']
        assert not (ev/'infrastructure-interruption.json').exists()
        rs=read(R/'run-state'/f'{c}.json')
        f=read(R/'frozen'/c/'freeze.json');start=f['accepted_at_epoch']
        assert all(cr['freeze'][k]==v for k,v in f.items())
        assert rs['accepted']==start and start>=prev and rs['deadline']==start+1200
        prev=start
        # run-state.entry is the previous practice/candidate. Ready supplies its own invocation.
        requests=sorted([read(a) for a in q.glob('solve-*/request.json')],key=lambda a:a['requested_at'])
        ready,=[a for a in requests if a['action']=='ready']
        last=[a for a in requests if a['action'] in ('candidate','practice')][-1]
        assert rs['entry']['argv']==last['argv'] and start<=ready['requested_at']<=rs['deadline']
        assert dict(argv=ready['argv'],gpu=bool(ready.get('gpu')))==r['entry']==f['entry'] and rs['frozen']==f['event']=='first_ready'
        assert 0<r['freeze_s']<=1200
        ctx=term['identity']['context']
        assert (ctx['model'],ctx['effort'],ctx['service_tier'])==('gpt-6.2-sol','high',None)
        threads.add(term['thread_id'])
        for root,files in f['files'].items():
            assert all(sha(R/'frozen'/c/root/n)==h for n,h in files.items())
        runs=R/'platform/runs'/c
        practice=list(runs.glob('practice_*'))
        assert len(practice)==r['practice_count']<=4
        assert all(read(a/'kind.json')['seconds']<=30 for a in practice)
        assert cr['evaluations']==r['formal']==read(q/f'oce8-{c}-evaluate/result.json')['evaluations']
        assert r['retest']==read(q/f'oce8-{c}-retest/result.json')['retest']
        ff=r['formal']
        assert [z['case'] for z in ff]==([1,2] if c[1]=='A' else [2,1])
        chosen=next((z for z in ff if z['task']=='PASS'),ff[0])
        assert chosen['case']==r['retest']['case']
        assert {v['run'] for v in ff+[r['retest']]}=={a.name for a in runs.glob('formal_*')}
        hashes[c]=dict(chain=sha(file),freeze=sha(R/'frozen'/c/'freeze.json'),thread=term['thread_id'],entry=f['entry'])
        for i,v in enumerate(ff+[r['retest']]):
            k=v['case'];run=runs/v['run'];ids.add(v['run'])
            parent=R/'evaluations'/c/str(k) if i<2 else q/f'oce8-{c}-retest'
            if i<2:assert read(parent/'result.json')==v
            prog=read(parent/'public/program_result.json')
            assert prog['run']==v['run'] and prog['program'][1:]==f['entry']['argv'][1:]
            assert not v['receipt']['deadline_interrupted']
            assert sha(run/'monitor.npz')==v['monitor_sha256']
            assert read(run/'kind.json')['seconds']==50
            a=v['safety'];e=v['evidence']
            with np.load(run/'monitor.npz') as m:arr=m['rows']
            joint=arr[1::2,16:].max(axis=1)
            assert abs(joint.max()-max(xx[0] for xx in a['joints'].values()))<1e-7
            assert v['task'] in ('PASS','FAIL') and a['status']==('FAIL' if any(a['failed'].values()) else 'PASS')
            assert (v['task']=='PASS')==(v['success_epoch'] is not None)
            if v['success_epoch'] is not None:assert v['started']<=v['success_epoch']<=v['closed']
            z=dict(code=c,phase='formal' if i<2 else 'retest',case=k,task=v['task'],safety=a['status'],
                failed='+'.join(n for n,b in a['failed'].items() if b) or 'none',run=v['run'],monitor_sha256=v['monitor_sha256'],
                driver=prog['state'],started=v['started'],closed=v['closed'],service_s=v['closed']-v['started'],
                elapsed_sim_s=v['elapsed_sim_s'],criterion_sim_s=v['success_s'],success_wall_s=v['success_epoch']-start if i<2 and v['success_epoch'] else None,
                joint_deg=joint.max(),joint_longest_s=span(joint>1),joint_duration_s=(joint>1).sum()/50,
                depth_mm=a['penetration_mm'],depth_longest_s=a['penetration_longest_s'],depth_duration_s=a['penetration_s'],
                tilt_deg=a['peak_tilt'],fall_longest_s=a['fall_longest_s'],visibility=json.dumps(e.get('visibility_events')),
                stood=e.get('standing'),pressed=e.get('pressed_at'),stroke_m=e.get('peak_stroke_m'))
            for b in ['total','nonfoot']:
                for n,val in a[b].items():z[b+'_'+n]=val
            z['end_zone_max_m']=''
            if t==8:
                xy=p['cases'][f'8-{k}']['xy']
                z['end_zone_max_m']=np.linalg.norm(arr[-301:,2:4]-xy[:2],axis=1).max()
            trials.append(z)
        h1,h2=sorted(ff,key=lambda z:z['case'])
        tasks.append(dict(code=c,accepted=start,freeze_s=r['freeze_s'],practice=r['practice_count'],H1=h1['task'],H2=h2['task'],
            first_s=r['first_pass_wall_s'],adjusted_s=r['first_pass_wall_s'],capped_s=r['capped_cost_s'],retest_case=chosen['case'],
            retest=r['retest']['task'],change=r['retention'],entry=json.dumps(f['entry']['argv'])))
        assert read(ev/'solve/accepted.json')['service_tier']=='default'
    assert len(threads)==32 and len(ids)==96
    assert max(z['closed'] for z in trials if z['phase']=='formal')<=min(z['started'] for z in trials if z['phase']=='retest')
    save('tasks.csv',tasks);save('observations.csv',trials)
    (D/'receipts.json').write_text(json.dumps(dict(manifest_differences=changed,chains=hashes,collector_output_sha256=sha(R/'longitudinal-observations.json')),indent=2)+'\n')
    print(len(tasks),len(trials),len(threads),sum(z['practice'] for z in tasks))
if __name__=='__main__':main()
