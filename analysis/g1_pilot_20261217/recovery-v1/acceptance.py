import csv
import hashlib
from hash_compat import file_sha256
import json
import re
from collections import Counter
from pathlib import Path
import subprocess
import tarfile

from pilot_runtime import JUDGE_PY, START, verify_reset
from review import digest

HERE=Path(__file__).resolve().parent
RAW=HERE.parents[3]/'oce-g1-pilot-20261217'
REC=RAW/'recovery-v1'
SCORER=HERE.parents[1]/'z13_20261215'/'j_score.py'

def read(path):
    return json.loads(path.read_text())

def get_hash(path):
    with path.open('rb') as stream:
        return file_sha256(stream)

def independent(folder, case):
    verify_reset(folder,case,frame=True)
    verdict=read(folder/'result.json')
    replay_score=json.loads(subprocess.check_output([str(JUDGE_PY),str(SCORER),str(folder)]))
    assert all(verdict[key]==val for key,val in replay_score.items()),folder
    assert verdict['initial_sha256']==START[case][0],folder
    assert verdict['rc']==int((folder/'rc').read_text()),folder
    return verdict

def native_history(path,seat):
    with tarfile.open(path,'r:gz') as bundle:
        try:
            member=bundle.extractfile(f'{seat}/native.jsonl')
        except KeyError:
            member=None
        events=[json.loads(row) for row in member] if member else []
    final=[e['params']['item'].get('text','') for e in events
           if e.get('type')=='item/completed' and
           e.get('params',{}).get('item',{}).get('type')=='agentMessage' and
           e['params']['item'].get('phase')=='final_answer']
    return events,final

def device_summary(seat):
    log=REC/'logs'/seat
    events=[]
    hosts=set()
    for folder in log.iterdir():
        if not folder.is_dir():
            continue
        for line in (folder/'proxy.log').read_text(errors='replace').splitlines() if (folder/'proxy.log').is_file() else []:
            hit=re.match(r'^(?:CONNECT|GET|POST|HEAD) ([^ ]+)',line)
            if hit:
                hosts.add(hit[1])
        if not (folder/'req').is_file():
            continue
        req=read(folder/'req')
        res=read(folder/'res') if (folder/'res').is_file() else {}
        at=float((folder/'start').read_text())
        end=float((folder/'end').read_text()) if (folder/'end').is_file() else None
        events.append(dict(id=folder.name,operation=req['name'],at=at,end=end,rc=res.get('rc'),
                           error=res.get('error'),service_exit_code=res.get('service_exit_code')))
    events.sort(key=lambda x:x['at'])
    first=float((log/'started').read_text()) if (log/'started').is_file() else None
    disruptions=[]
    for i,e in enumerate(events):
        if e['operation']=='robot' and e['error'] and e['error']!='budget elapsed':
            next_robot=next((x for x in events[i+1:] if x['operation']=='robot'),None)
            disruptions.append(dict(**e,restart=next_robot['id'] if next_robot else None,
                                    restart_gap_s=round(next_robot['at']-e['end'],3)
                                    if next_robot and e['end'] else None))
    return dict(started=first,requests=events,disruptions=disruptions,public_hosts=sorted(hosts))

def audit():
    plan=read(HERE/'ATTEMPTS.json')
    reviews=read(HERE/'REPORT_REVIEW.json')
    checks={}
    for i,(label,case) in enumerate((('S','supine'),('H','h1'))):
        folder=RAW/'eval'/'a0-1'/str(i)
        checks[label]=independent(folder,case)
    out=[dict(seat='a0-1',target='a0-1',condition='A0',method='valid_formal',
              two_start=True,success=True,technical=checks,report='沿用原报告复核')]
    for row in plan:
        seat=row['id']
        summary=read(REC/'dispatch'/f'{seat}.closed.json')
        state=summary['sysu']
        archive=Path(summary['native']['path'])
        assert get_hash(archive)==summary['native']['sha256'],archive
        events,final=native_history(archive,seat)
        thread=next((e for e in events if e.get('type')=='thread'),None)
        if thread:
            settings=thread['settings']
            assert settings['model']=='gpt-6.2-sol' and settings['reasoningEffort']=='high' and settings['serviceTier']=='default'
            assert settings['instructionSources']==(['/scene/AGENTS.md'] if row['condition']=='A2' else [])
        data=dict(seat=seat,target=row['target_seat'],condition=row['condition'],method=summary['classification'],
                  technical={},formal_attempts={},report=reviews[seat]['note'],report_verdict=reviews[seat]['verdict'],
                  native=summary['native'],device=device_summary(seat))
        assert final or reviews[seat]['verdict'] in ('missing','no_delivery','facility_missing'),seat
        if state['eval']:
            assert digest(REC/('frozen-'+seat))==state['eval']['candidate_sha256']
            for label,case in (('S','supine'),('H','h1')):
                attempts=state['eval']['starts'][label]
                data['formal_attempts'][label]=attempts
                accepted=[a for a in attempts if a['complete']]
                assert len(accepted)<=1
                if accepted:
                    folder=Path(state.get('eval_directory',REC/'eval'/seat))/accepted[0]['attempt']
                    data['technical'][label]=independent(folder,case)
        data['two_start']=all(data['technical'].get(k,{}).get('sustained') is True for k in ('S','H'))
        data['success']=data['two_start'] and data['report_verdict']=='consistent'
        if state['frozen']:
            data['freeze']=state['frozen']
        out.append(data)
    return out

def publish(results):
    cols=['seat','target_seat','condition','start','seat_status','formal','strict','post_exit_span_s',
          'rc','safety','peak_nonfoot_ground_N','accepted_low','command_rejects','report_verdict']
    with (HERE/'RESULTS_RECOVERY.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=cols)
        writer.writeheader()
        for seat in results:
            for start in ('S','H'):
                v=seat['technical'].get(start)
                writer.writerow(dict(seat=seat['seat'],target_seat=seat['target'],condition=seat['condition'],
                                     start=start,seat_status=seat['method'],formal='yes' if v else 'no',
                                     strict=('pass' if v['sustained'] else 'fail') if v else '',
                                     post_exit_span_s=v.get('span_s') if v else '',rc=v.get('rc') if v else '',
                                     safety=v.get('safety_status') if v else '',
                                     peak_nonfoot_ground_N=v.get('peak_nonfoot_ground_N') if v else '',
                                     accepted_low=v.get('accepted_low') if v else '',
                                     command_rejects=v.get('command_rejects') if v else '',
                                     report_verdict=seat.get('report_verdict','consistent')))
    (HERE/'ACCEPTANCE.json').write_text(json.dumps(results,indent=2,ensure_ascii=False)+'\n')

if __name__=='__main__':
    publish(audit())
