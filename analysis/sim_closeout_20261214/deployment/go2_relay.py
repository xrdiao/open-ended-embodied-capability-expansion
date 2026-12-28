"""Go2 branch of the existing single-worker E3 relay."""
from pathlib import Path
from datetime import datetime
import os
import shutil
import subprocess
import time

from bridge_common import dump, iso, pack, read, unpack
from prepare_e5 import ROOT, files
from deployment_integrity import validate_deployment

CODES=('R1','C1','C2','R2','RESTORE-Go2')
PHASES={'practice':('practice',50),'first':('first',55),'reuse':('reuse',55),
        'restore':('reuse',55)}


def run_go2(code, request, job, lock):
    from sysu_relay import state, update
    action=request['action']
    current=state(code)
    if action=='baseline':
        if code!='RESTORE-Go2':
            raise ValueError('Only the approved library restoration has an additional public payload')
        pack(job/'output.tar',ROOT/'go2-recovery',('work','skills'))
        return {'library_entry':'work/go2-follow/follow_go2.py'}
    if action=='resume_clock':
        accepted=float(request['accepted'])
        original_deadline=float(request['original_deadline'])
        count=int(request['expected_practice_count'])
        paused=float(request['interrupted_at'])
        resumed=float(request['resumed_at'])
        prior=current.get('infrastructure_clock')
        if current.get('phase')!='solve' or current.get('accepted')!=accepted:
            raise ValueError('Resume requires the original solve acceptance')
        if current.get('practice_count')!=count or current.get('practice_run')!=request['practice_run_id']:
            raise ValueError('Resume must preserve the existing practice reservation')
        if original_deadline!=accepted+1500 or resumed<paused:
            raise ValueError('Invalid original budget or interruption interval')
        receipt=read(ROOT/'queue'/code/f'oce27-{code}-practice-{count:02d}'/'result.json')
        completed=datetime.fromisoformat(receipt['completed_at_utc']).timestamp()
        if receipt.get('run_id')!=request['practice_run_id'] or abs(completed-paused)>.001:
            raise ValueError('Interruption start must match the completed original practice receipt')
        credit=resumed-paused
        clock=dict(original_accepted=accepted,original_deadline=original_deadline,
            interrupted_at=paused,resumed_at=resumed,excluded_wall_s=credit,
            adjusted_deadline=original_deadline+credit,practice_count_preserved=count,
            practice_run_id=request['practice_run_id'])
        if prior and prior!=clock:
            raise ValueError('A different interruption credit was already recorded')
        if not prior and current.get('deadline')!=original_deadline:
            raise ValueError('Unexpected existing preparation deadline')
        (ROOT/'evidence'/code).mkdir(parents=True,exist_ok=True)
        current.update(deadline=clock['adjusted_deadline'],infrastructure_clock=clock)
        update(code,current)
        (ROOT/'evidence/budgets'/f'{code}.deadline').write_text(str(current['deadline']))
        dump(ROOT/'evidence'/code/'infrastructure-clock.json',clock)
        return current
    if action=='arm':
        phase=request['phase']
        accepted=float(request['accepted'])
        phase_deadline=accepted+(1500 if phase=='solve' else 300)
        if current.get('phase')==phase:
            if current['accepted']!=accepted:
                raise ValueError('Conflicting acceptance receipt')
        elif phase not in ('solve','reuse','restore'):
            raise ValueError('Invalid phase')
        else:
            current.update(phase=phase,accepted=accepted,deadline=phase_deadline)
            update(code,current)
        if phase=='solve':
            (ROOT/'evidence/budgets'/f'{code}.deadline').write_text(str(current['deadline']))
        return current
    if action=='status':
        return current
    if action not in PHASES:
        raise ValueError('Invalid operation for Go2')
    phase,seconds=PHASES[action]
    if action=='first' and code=='RESTORE-Go2' or action=='restore' and code!='RESTORE-Go2':
        raise ValueError('Operation outside fixed batch')
    if action=='practice':
        if current.get('phase')!='solve' or not current['accepted']<=request['requested_at']<=current['deadline'] or time.time()>=current['deadline']:
            raise ValueError('Outside the original development window')
        index=current.get('practice_count',0)+1
        if index>3:
            raise ValueError('Practice budget exhausted')
    else:
        if action=='first' and current.get('phase')!='solve' or action in ('reuse','restore') and current.get('phase')!=action:
            raise ValueError('Wrong formal phase')
        if current.get(action+'_run'):
            raise ValueError('Formal run already reserved')
        if action in ('reuse','restore') and not current['accepted']<=request['requested_at']<=current['deadline']:
            raise ValueError('Invocation submitted outside the 300-second window')
        index=1
    argv=request['argv']
    if not argv or not all(isinstance(item,str) and item for item in argv):
        raise ValueError('Missing executable entry')
    run=f'E6-{code}-{action.upper()}-{index:03d}'
    workspace=ROOT/'snapshots'/run
    retry=request.get('retry_of')
    if retry:
        previous=ROOT/'queue'/code/retry
        old_request=read(previous/'request.json',{})
        old_result=read(previous/'result.json',{})
        if (action!='restore' or code!='RESTORE-Go2' or current.get('restore_run')
                or old_result.get('error')!='Restoration must use the retained, unchanged library artifact'
                or any(old_request.get(k)!=request.get(k) for k in ('action','argv','requested_at'))
                or (workspace/'evidence'/run/'execution.json').exists()):
            raise ValueError('Only the original unexecuted restoration submission can be resumed')
    workspace.mkdir(parents=True,exist_ok=bool(retry))
    unpack(job/'input.tar',workspace,('work','artifact-cache'))
    for name in ('robot','sdk'):
        if retry and (workspace/name).exists():
            assert files(workspace/name)==files(ROOT/'go2-public'/name)
        else:
            shutil.copytree(ROOT/'go2-public'/name,workspace/name)
    entry=workspace/argv[0]
    if Path(argv[0]).is_absolute() or not entry.resolve().is_relative_to(workspace) or not os.access(entry,os.X_OK):
        raise ValueError('Entry must be executable within the public workspace')
    restoration=None
    if action=='restore':
        stable='work/go2-follow/follow_go2.py'
        declaration=read(ROOT/'deployment/restore-go2.json')
        integrity=validate_deployment(workspace,argv,declaration)
        retained={path.removeprefix('work/'):checksum
                  for path,checksum in integrity['checked_files'].items()
                  if path.startswith('work/')}
        supplied=files(workspace/'work')
        restoration=dict(stable_entry=stable,retained_files_unchanged=True,
            retained_files=retained,added_deployment_files={path:checksum for path,checksum in supplied.items() if path not in retained},
            deployment_integrity=integrity,retry_of=retry)
    dump(job/'invocation.json',dict(argv=argv))
    dump(job/'files-before.json',files(workspace))
    if action=='practice':
        current['practice_count']=index
    current[action+'_run']=run
    update(code,current)
    with lock,(job/'process.log').open('wb') as log:
        proc=subprocess.run(['bash','run_go2.sh',run,phase,str(workspace),
                             str(job/'invocation.json'),str(seconds)],
                            cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
    evidence=workspace/'evidence'/run
    if evidence.is_dir():
        pack(job/'output.tar',workspace,('evidence',))
    result=dict(run_id=run,exit_code=proc.returncode,requested_at_epoch=request['requested_at'],
                execution=read(evidence/'execution.json'), policy_files=read(job/'files-before.json'),
                received_at_utc=read(job/'request.json').get('received_at_utc'))
    if restoration:
        result['restoration_contract']=restoration
    if action!='practice':
        result['review']=read(ROOT/'evidence'/run/'review.json')
    return result
