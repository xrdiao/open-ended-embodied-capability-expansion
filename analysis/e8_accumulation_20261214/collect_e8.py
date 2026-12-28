"""Offline E8 arithmetic. Review provenance candidates by function before counting any reuse."""
from pathlib import Path
import json,hashlib,statistics
HERE=Path(__file__).resolve().parent
ROOT=Path('/home/sysu/atest/oce-e8-20261214')
def read(f):
    if f.exists():return json.loads(f.read_text())
    return {}
def calls(folder,files):
    found=set()
    for p in folder.glob('invoked-*.jsonl'):
        for line in p.read_text().splitlines():
            try:
                path,digest,func,lineno=json.loads(line)
            except ValueError:continue
            if path.startswith(('deps/','skills/robot-skill-runtime/','skills/capability-acquisition/','skills/autonomous-robot-task-execution/')):continue
            if files.get(path)!=digest:continue
            found.add((path,digest,func,lineno))
    return found
def collect():
    assert hashlib.sha256((HERE/'PROTOCOL.json').read_bytes()).hexdigest()=='0ca983a7fdbe59116349e5e46884b515140a541bb37873179edf50c577fe0964'
    output={}
    for arm in ['OA','NA','NB','OB']:
        prior={};rows=[]
        for t in range(1,9):
            code=arm+str(t)
            frozen=read(ROOT/f'frozen/{code}/freeze.json')
            dest=ROOT/'queue'/code
            first=read(dest/f'oce8-{code}-evaluate/result.json').get('evaluations',[])
            if not frozen or len(first)!=2:continue
            ret=read(dest/f'oce8-{code}-retest/result.json').get('retest')
            successful=[s for s in first if s['task']=='PASS']
            ok=bool(successful);accepted=frozen['accepted_at_epoch']
            early=min(1200,max(0,frozen['frozen_at_epoch']-accepted))
            missing=any(s['task']=='MISSING' for s in first)
            entry=frozen['entry'];work=frozen['files']['work']
            evidence=[]
            for s in first:
                base=ROOT/'evaluations'/code/str(s['case'])/'public'
                for path,sha,func,line in sorted(calls(base,work)):
                    evidence.append(dict(case=s['case'],path=path,sha=sha,function=func,line=line,prior_snapshot_tasks=prior.get(sha,[])))
            for digest in set(work.values()):prior.setdefault(digest,[]).append(t)
            outcome=None
            if ret:
                assert ret['case']==(successful or first)[0]['case']
                outcome=('missing' if ret['task']=='MISSING' or (missing and not ok) else 'unavailable' if ret['task']=='NO_ENTRY' else ('retained' if ok else 'gained') if ret['task']=='PASS' else ('lost' if ok else 'still_failed'))
            rows.append(dict(code=code,first_pass_wall_s=successful[0]['success_epoch']-accepted if ok else None,
                success=True if ok else None if missing else False,both_pass=len(successful)==2,
                freeze_s=frozen['frozen_at_epoch']-accepted,capped_cost_s=early if ok else None if missing else 1200,
                entry=entry,formal=first,practice_count=len(list((ROOT/'platform/runs'/code).glob('practice_*'))),
                retest=ret,retention=outcome,verified_python_entry_events=evidence))
        out=dict(tasks=rows)
        for label,which in [('early',[1,2,3]),('late',[6,7,8])]:
            group=[s for s in rows if int(s['code'][-1]) in which]
            if len(group)==3 and all(s['success'] is not None for s in group):
                out[label]=dict(successes=sum(s['success'] for s in group),capped_mean_s=statistics.mean(s['capped_cost_s'] for s in group),
                                actual_preparation_mean_s=statistics.mean(s['freeze_s'] for s in group),practices=sum(s['practice_count'] for s in group))
        if 'late' in out and 'early' in out:out['late_minus_early_s']=out['late']['capped_mean_s']-out['early']['capped_mean_s']
        output[arm]=out
    return output
if __name__=='__main__':
    data=collect()
    (ROOT/'longitudinal-observations.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    print({arm:len(group['tasks']) for arm,group in data.items()})
