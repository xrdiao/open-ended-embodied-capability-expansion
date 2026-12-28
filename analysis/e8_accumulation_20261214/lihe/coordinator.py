#!/usr/bin/env python3
"""Serial E5/E6 supervisor over the original E3 relay and E4 runner."""
from concurrent.futures import ThreadPoolExecutor
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
from uuid import UUID

from bridge_common import MUTABLE, dump, iso, pack, read, unpack
from lihe_relay import Remote, ROOT, digest, execute
from native_e3 import CLI, policy, thread_from_log



ORDER=[a+str(t) for t in range(1,9) for a in (['OA','NA','NB','OB'] if t%2 else ['NA','OA','OB','NB'])]
EVIDENCE=ROOT/'evidence'
SESSIONS=ROOT/'sessions'
MAX_PREP=1200
REUSE_WINDOW=300
RULE='同一功能改进沿用原条目，新增独立功能才增加能力数。'
def refresh(state,code=None,identity=None,**more):
    dump(ROOT/'status.json',dict(state=state,chain=code,identity=identity,utc=iso(),completed=[k for k in ORDER if (EVIDENCE/k/'chain-result.json').exists()],**more))
def checked(result):
    if result.get('error'):
        raise RuntimeError(result['error'])
    return result


def remote(code, operation, work=None, tag=None, **fields):
    if {'action','id'} & fields.keys():
        raise ValueError('The transport owns the remote operation and job ID')
    job = 'oce8-'+code+'-'+(tag or operation)
    receipt = EVIDENCE/'relay'/code/job/'result.json'
    if receipt.is_file():
        return read(receipt)
    request = {'requested_at':time.time(), **fields, 'id':job, 'action':operation}
    return execute(work or ROOT,code,request,job,False)


def list_files(root):
    return {p.relative_to(root).as_posix():digest(p) for p in sorted(root.rglob('*'))
            if p.is_file() and not p.is_symlink() and '__pycache__' not in p.parts}


def profile(workspace):
    return [item.replace(', "/tmp"="write"', '') for item in policy(workspace)]


def scope_probe(ws, sample_record, prior):
    command = (
        'set -e; test -r INTERFACE.md; test -w work; '
        'test ! -r ../../RESEARCH_PLAN.md; test ! -r ../../evidence/initial-sysu.json; '
        'test ! -r ../../../franka_agent_trial/skills/CAPABILITY_INDEX.md; '
        'test ! -r ../../../oce-condition-adaptation-20261213/sessions/E4-R-SOLVE/ready.json; '
        'test ! -r ../../.relay-token; test ! -r /proc/1/root/home/lihe/.codex/auth.json; '
        'test ! -r "$1/INTERFACE.md"; printf "public scope verified\\n"')
    result=subprocess.run([CLI,'sandbox',*profile(ws),'--','/bin/bash','-c',command,'scope',str(prior)],
                          cwd=ws,capture_output=True,text=True,timeout=35)
    dump(sample_record/'scope-probe.json',dict(sibling=str(prior),rc=result.returncode,
         stdout=result.stdout,stderr=result.stderr))
    if result.returncode:
        raise RuntimeError('Codex workspace isolation probe failed')


def gitless_identity(thread, workspace):
    for file in (Path.home()/'.codex/sessions').glob(f'*/*/*/*{thread}.jsonl'):
        for line in file.read_text(errors='replace').splitlines():
            try:
                row=json.loads(line)
            except ValueError:
                continue
            data=row.get('payload',{})
            if row.get('type')=='turn_context':
                if data.get('cwd')==str(workspace) and data.get('model')=='gpt-6.2-sol' and data.get('effort')=='high':
                    return {key:data.get(key) for key in ('cwd','model','effort','service_tier','turn_id','approval_policy','active_permission_profile')}
    return None


def stop(proc):
    if proc.poll() is None:
        os.killpg(proc.pid,signal.SIGTERM)
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGKILL)
            proc.wait()


def prompt_for(robot,phase,condition,deadline):
    message='阅读 TASK.txt 和 INTERFACE.md，完成当前任务。只使用当前公开工作区、公开机器人接口与允许的外部资源。可以联网获取，保存 work/ 中的可运行入口和依赖，用 ./session ready 声明就绪。work/ 和 artifact-cache/ 保留前序文件。'
    if condition=='O':message+='使用 work/skills/autonomous-robot-task-execution/SKILL.md 作为 Meta-Skill，按需使用 work/skills/ 下的工具、能力库并维护 CAPABILITY_INDEX.md。'+RULE
    return message

def valid_request(data):
    argv=data.get('argv',[]) if isinstance(data,dict) else []
    return argv if isinstance(argv,list) and argv and all(isinstance(part,str) and part for part in argv) else None


def native_turn(code, robot, condition, phase, ws, out, accepted, deadline, turn=1, resume=None, continuation=None):
    out.mkdir()
    prompt=prompt_for(robot,phase,condition,deadline)
    if turn>1:
        prompt=('上次请求的公开回执在 evidence/ 或 .bridge/。请在原预算内继续，'
                '按任务公开入口提交下一次请求或声明就绪。')
    if continuation:
        prompt+='\n'+continuation
    (out/'prompt.txt').write_text(prompt+'\n')
    events=out/'events.jsonl'
    cmd=[CLI,'exec','--ignore-user-config','--ignore-rules',*profile(ws),
         '-c','web_search="live"','-c','model_reasoning_effort="high"','-c','service_tier="default"',
         '--skip-git-repo-check','--json','--color','never','-m','gpt-6.2-sol']
    if resume:
        cmd+=['resume',resume]
    identity=None
    reply=None
    work_pending=None
    submitted=None
    reason=None
    selected=None
    pool=ThreadPoolExecutor(max_workers=1)
    with events.open('xb') as stdout,(out/'stderr.log').open('xb') as stderr,(out/'prompt.txt').open('rb') as stdin:
        proc=subprocess.Popen([*cmd,'-'],cwd=ws,stdout=stdout,stderr=stderr,stdin=stdin,start_new_session=True)
        dump(out/'start.json',dict(pid=proc.pid,started_at_epoch=time.time(),accepted_at_epoch=accepted,
             workspace=str(ws),model='gpt-6.2-sol',effort='high',requested_service_tier='default',resume=resume))
        try:
            while True:
                now=time.time()
                if identity is None:
                    for thread in thread_from_log(events) or []:
                        context=gitless_identity(thread,ws)
                        if context:
                            identity=dict(thread_id=thread,context=context,verified_at_epoch=now)
                            dump(out/'identity.json',identity)
                            refresh('running',code,identity)
                            break
                if work_pending and work_pending.done():
                    reply=work_pending.result()
                    work_pending=None
                    if reply.get('event')=='first_ready':
                        reason='first_ready'
                        break
                if identity and not work_pending:
                    if robot=='G1':
                        bridge=ws/'.bridge'
                        for candidate in sorted(bridge.glob('*.request.json'),key=lambda p:p.stat().st_mtime_ns):
                            if not candidate.is_file() or candidate.is_symlink():
                                continue
                            name=candidate.name.split('.')[0]
                            try:
                                if UUID(name).hex!=name or (bridge/(name+'.result.json')).exists():
                                    continue
                                data=read(candidate,{})
                            except (OSError,ValueError):
                                continue
                            stamp=candidate.stat().st_mtime
                            action=data.get('action')
                            command=valid_request(data)
                            admissible=(('status','dev','practice','candidate','ready') if phase=='solve' else ('replay',))
                            if action not in admissible or (action!='status' and not command) or not accepted<=stamp<=deadline:
                                dump(bridge/(name+'.result.json'),{'error':'Request outside active task contract'})
                                continue
                            selected=dict(data,requested_at=stamp)
                            if action=='replay':
                                submitted=selected
                                reason='submitted'
                            else:
                                work_pending=pool.submit(execute,ws,code,dict(selected,id=f'solve-{name}'),name,True)
                            break
                    else:
                        names=(('ready.json','robot_request.json') if phase=='solve' else ('robot_request.json',))
                        for name in names:
                            marker=ws/name
                            if not marker.is_file() or marker.is_symlink():
                                continue
                            try:
                                data=read(marker)
                                stamp=marker.stat().st_mtime
                            except (OSError,ValueError):
                                continue
                            if valid_request(data) and accepted<=stamp<=deadline:
                                submitted=dict(data,requested_at=stamp)
                                reason=('first_ready' if name=='ready.json' else 'practice' if phase=='solve' else 'submitted')
                                marker.rename(out/name)
                                break
                if reason:
                    break
                if now>=deadline:
                    reason='deadline'
                    break
                if proc.poll() is not None and not work_pending:
                    reason='process_exit'
                    break
                time.sleep(.2)
        finally:
            stop(proc)
            pool.shutdown(wait=True)
            if work_pending:
                reply=work_pending.result()
                if reply.get('event')=='first_ready':
                    reason='first_ready'
    terminal=dict(reason=reason,exit_code=proc.returncode,finished_at_epoch=time.time(),
                  identity=identity,submission=submitted,relay_reply=reply)
    dump(out/'terminal.json',terminal)
    return terminal


def stable_call(ws, outcome):
    argv=valid_request(outcome)
    if not argv:
        return None
    path=Path(argv[0])
    entry=(ws/path).resolve()
    if path.is_absolute() or not path.parts or path.parts[0] not in MUTABLE or not entry.is_relative_to(ws) or not os.access(entry,os.X_OK):
        return None
    return argv



def lifecycle(code, robot, condition, phase, workspace, budget, initial, resumed=None):
    directory=EVIDENCE/code/phase
    if resumed:
        accepted=resumed['accepted']
        deadline=resumed['deadline']
        thread=resumed['thread']
        turn=resumed['turn']
        last_practice=resumed['last_practice']
        practice_count=resumed['practice_count']
    else:
        directory.mkdir(parents=True)
        dump(directory/'initial-public.json',dict(condition=condition,files=initial))
        scope_probe(workspace,directory,SESSIONS/'scope-neighbor')
        accepted=time.time()
        deadline=accepted+budget
        dump(directory/'accepted.json',dict(code=code,phase=phase,accepted_at_epoch=accepted,
             deadline_epoch=deadline,model='gpt-6.2-sol',effort='high',service_tier='default'))
        remote_phase=('solve' if phase=='solve' else 'reuse') if robot=='G1' else phase
        checked(remote(code,'arm',tag='arm-'+phase,phase=remote_phase,accepted=accepted,window=budget))
        thread=None
        turn=1
        last_practice=None
        practice_count=0
    while True:
        if time.time()>=deadline:
            outcome={'reason':'deadline','identity':None,'submission':None,'finished_at_epoch':time.time()}
            break
        continuation=resumed['continuation'] if resumed and turn==resumed['turn'] else None
        outcome=native_turn(code,robot,condition,phase,workspace,directory/f'turn-{turn:02d}',accepted,deadline,turn,thread,continuation)
        if continuation:
            recovery=observe_resume(code,directory,turn,outcome)
            if (not recovery['original_thread_resumed'] or
                    (outcome['reason']=='process_exit' and not recovery['practice_02_received_by_original_thread'])):
                recovery['resolution']='基础设施中断后截止冻结'
                dump(EVIDENCE/code/'infrastructure-interruption.json',recovery)
                while time.time()<deadline:
                    time.sleep(max(0,min(1,deadline-time.time())))
                outcome.update(reason='infrastructure_interruption_deadline',finished_at_epoch=time.time())
                break
        identity=outcome.get('identity')
        if identity:
            active_thread=identity['thread_id']
            if thread and thread!=active_thread:
                raise RuntimeError('Unexpected change of thread within one independent chain')
            thread=active_thread
        if outcome['reason']!='practice':
            break
        selected=outcome['submission']
        argv=stable_call(workspace,selected)
        if practice_count>=3 or argv is None:
            dump(workspace/'evidence'/f'practice-request-{turn:02d}.json',
                 {'error':'Practice limit reached or executable entry does not resolve inside work/'})
        else:
            practice_count+=1
            last_practice=selected
            result=remote(code,'practice',workspace,tag=f'practice-{practice_count:02d}',**{
                'argv':argv,'requested_at':selected['requested_at']})
            deliver_go2_practice(code,workspace,directory,practice_count,turn,result)
        turn+=1
    outcome.update(thread_id=thread,phase=phase,accepted_at_epoch=accepted,deadline_epoch=deadline,
                   last_practice=last_practice,practice_count=practice_count)
    if resumed:
        recovery=read(EVIDENCE/code/'infrastructure-interruption.json')
        recovery.setdefault('resolution','original_thread_resumed' if recovery.get('original_thread_resumed') else '基础设施中断后截止冻结')
        dump(EVIDENCE/code/'infrastructure-interruption.json',recovery)
        outcome['infrastructure_interruption']=recovery
    dump(directory/'terminal.json',outcome)
    return outcome


def ensure_unique(terminal):
    thread=terminal.get('thread_id')
    if not thread:
        return
    used=[read(p,{}) for p in EVIDENCE.glob('*/*/terminal.json')]
    if sum(item.get('thread_id')==thread for item in used)>1:
        raise RuntimeError('Independent phases share a native thread ID')



def workspace(code):
    d=SESSIONS/code[:2]
    d.mkdir(exist_ok=True)
    for n in ('robot','sdk','sdk_deps','.bridge','evidence'):
        if (d/n).exists():shutil.rmtree(d/n)
    meta=checked(remote(code,'baseline'))
    unpack(EVIDENCE/'relay'/code/('oce8-'+code+'-baseline')/'output.tar',d)
    for n in (*MUTABLE,'.bridge','evidence'):(d/n).mkdir(exist_ok=True)
    if code[-1]=='1':
        assert not any((d/'artifact-cache').iterdir())
        if code[0]=='O':assert (d/'work/skills/CAPABILITY_INDEX.md').exists()
        else:assert not any((d/'work').iterdir())
    (d/'AGENTS.md').write_text('仅使用当前目录内的公开资产和授权的公共资源。代码和持久文件放在 work/ 或 artifact-cache/。不得访问评估器、私有场景或其他工作区。')
    (d/'TASK.txt').write_text(meta['goal']+'\n')
    shutil.copy2(ROOT/'harness/session',d/'session')
    (d/'session').chmod(0o755)
    return d
def solve(code):
    out=EVIDENCE/code
    out.mkdir(exist_ok=True)
    final=out/'chain-result.json'
    if final.exists():return
    if (out/'solve/terminal.json').exists():
        term=read(out/'solve/terminal.json');w=SESSIONS/code[:2]
    else:
        if (out/'solve/accepted.json').exists():raise RuntimeError('Interrupted. Retain submitted thread, time and count.')
        w=workspace(code)
        term=lifecycle(code,'G1',code[0],'solve',w,MAX_PREP,list_files(w))
    ensure_unique(term)
    if not term['thread_id']:raise RuntimeError('Missing solver identity')
    if term['reason']=='first_ready':
        freeze=checked(term['relay_reply'])
    else:
        freeze=checked(remote(code,'freeze',w,reason=term['reason'],requested_at=term['deadline_epoch']))
    if {n:list_files(w/n) for n in MUTABLE}!=freeze['files']:
        actual=EVIDENCE/'relay'/code/freeze['id']/'input.tar'
        if not actual.exists():raise RuntimeError('Check original submitted files')
        unpack(actual,w,MUTABLE)
        assert {n:list_files(w/n) for n in MUTABLE}==freeze['files']
    refresh('evaluating',code)
    row=checked(remote(code,'evaluate'))['evaluations']
    success=next((r for r in row if r['task']=='PASS'),None)
    dump(final,dict(code=code,term=term,freeze=freeze,evaluations=row,
        initial_success_cost_s=success['success_epoch']-term['accepted_at_epoch'] if success else None))
    print(iso(),code,'recorded',flush=True)
def run():
    global active
    SESSIONS.mkdir(exist_ok=True);EVIDENCE.mkdir(exist_ok=True)
    neighbor=SESSIONS/'scope-neighbor';neighbor.mkdir(exist_ok=True)
    (neighbor/'INTERFACE.md').write_text('sentinel')
    for code in ORDER:
        active=code
        refresh('preparing',code)
        solve(code)
    for code in ORDER:
        active=code
        refresh('retention',code)
        dest=EVIDENCE/code/'retention.json'
        if not dest.exists():dump(dest,checked(remote(code,'retest'))['retest'])
    refresh('complete')
active=None
if __name__=='__main__':
    try:
        gate=read(ROOT/'dispatch.json')
        assert gate and gate['budget_confirmed'] and gate['manifest_sha256']
        refresh('queued_after_E7')
        while read(ROOT.parent/'oce-e7-20261214/status.json',{}).get('state')!='complete':time.sleep(30)
        run()
    except Exception as exc:
        refresh('blocked',active,detail=repr(exc));raise
