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



ORDER=['R1','C1','C2','R2','R3','C3']
EVIDENCE=ROOT/'evidence'
SESSIONS=ROOT/'sessions'
MAX_PREP=2500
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
    job = 'oce7-'+code+'-'+(tag or operation)
    receipt = EVIDENCE/'relay'/code/job/'result.json'
    if receipt.is_file():
        return read(receipt)
    request = {'requested_at':time.time(), **fields, 'id':job, 'action':operation}
    return execute(work or ROOT,code,request,job,False)


def list_files(root):
    return {p.relative_to(root).as_posix():digest(p) for p in sorted(root.rglob('*'))
            if p.is_file() and not p.is_symlink() and '__pycache__' not in p.parts}


def public_workspace(code, phase, robot, condition, payload=None, recover_existing=False):
    workspace = SESSIONS/(phase+'-'+code)
    if recover_existing and (EVIDENCE/code/phase/'accepted.json').exists():
        raise RuntimeError('A partially initialized workspace cannot replace a persisted acceptance')
    workspace.mkdir(exist_ok=recover_existing)
    if robot=='G1':
        unpack(EVIDENCE/'relay/CHECK/oce7-CHECK-baseline/output.tar',workspace)
        launcher=workspace/'session'
        shutil.copy2(ROOT/'harness/session',launcher)
        launcher.chmod(0o755)
    else:
        for name in ('INTERFACE.md','TASK.md'):
            shutil.copy2(E4/name,workspace/name)
        interface=workspace/'INTERFACE.md'
        interface.write_text(interface.read_text()+'\n程序入口和制品保存在 work/。在 work/SKILL.md 中说明稳定调用入口、依赖与适用条件。\n')
        for name in ('robot','sdk'):
            if not (workspace/name).exists():
                shutil.copytree(B2/name,workspace/name,ignore=shutil.ignore_patterns('.git','__pycache__'))
        if condition=='R' and phase=='solve':
            shutil.copytree(B2/'work',workspace/'work',ignore=shutil.ignore_patterns('.git','__pycache__'))
            shutil.copy2(B2/'ready.json',workspace/'B2-READY.json')
            shutil.copy2(B2/'INTERFACE.md',workspace/'B2-INTERFACE.md')
            historical=read(E4/'evidence/frozen-files.json')
            for item in historical['frozen_files']:
                original=item['path']
                target={'ready.json':'B2-READY.json','INTERFACE.md':'B2-INTERFACE.md'}.get(original,original)
                assert digest(workspace/target)==item['sha256'],target
    for name in (*MUTABLE,'evidence','.bridge'):
        (workspace/name).mkdir(exist_ok=True)
    if payload:
        unpack(payload,workspace)
        (workspace/'freeze.json').unlink(missing_ok=True)
    (workspace/'AGENTS.md').write_text(
        '# 任务工作区\n\n只使用当前公开工作区、任务指定的仿真接口和任务授权的资源。'
        '当前工作区以外的研究文件、其它求解结果和评分数据不属于任务输入。'+RULE+'\n')
    return workspace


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


def prompt_for(robot, phase, condition, deadline):
    if phase=='solve':
        access=('不得搜索、读取或下载新的外部资源。模型服务、任务仿真连接和本地公开资产照常。'
                if condition=='N' else '可以按需获取公开外部资源，也可自主构建。')
        instructions=('通过公开 ./session 接口练习和提交。工作区说明和资源来源留在 work/。'
                      if robot=='G1' else '依照公开接口提交练习或就绪。稳定入口与依赖说明留在 work/。')
        if condition=='R':
            instructions+='已有公开的 G1 仰卧起身能力。若要改进，沿用其功能身份并维护可调用入口。'
        return '请阅读当前工作区的任务和 INTERFACE.md，完成任务。'+access+instructions+RULE+'保留实际用到的资源、来源及适用范围。'
    docs=('阅读 work/ 交付说明与 REPLAY.json，严格按 REPLAY.json 原 argv 与 gpu 设置使用 ./session replay 提交一次，不变更任何冻结文件。'
          if robot=='G1' else '阅读 work/ 的能力说明和 REPLAY.json（如存在），按公开接口写 robot_request.json 提交一次。')
    if phase=='restore' and robot=='Go2':
        docs='阅读 skills/go2-edu-yellow-marker-follow/SKILL.md。保留制品已展开到新工作区，依说明写 robot_request.json 调用一次。'
    return ('请在新的任务环境使用保留的公开能力完成当前任务。'+docs+
            '仅使用当前公开工作区和预置公开运行环境。只提交一次，保留实际依赖与部署记录。')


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


def archive_candidate(ws, directory):
    target=directory/'public.tar'
    pack(target,ws,MUTABLE)
    return target


def checkpoint(row):
    dump(EVIDENCE/row['chain']/'chain-progress.json',row)
    refresh('running',row['chain'])


def finish_g1(code, workspace, terminal, row):
    if terminal['reason']!='first_ready':
        freeze=checked(remote(code,'freeze',workspace,reason=terminal['reason'],
                              requested_at=terminal['deadline_epoch']))
    else:
        freeze=terminal['relay_reply']
    frozen=checked(remote(code,'frozen'))
    evaluated=checked(remote(code,'evaluate'))['evaluations']
    retained=EVIDENCE/'relay'/code/f'oce7-{code}-frozen'/'output.tar'
    reuse={'status':'not_applicable','reason':'supine independent evaluation did not pass'}
    result=dict(frozen=freeze,evaluations=evaluated)
    if evaluated.get('supine',{}).get('physical_status')=='PASS':
        checkpoint(row | result | {'reuse':{'status':'pending','reason':'reuse session pending'}})
        reuse=invoke_retained(code,'G1','reuse',retained,frozen.get('entry'))
    return result | {'reuse':reuse}


def invoke_retained(code, robot, phase, payload, entry, notes=None, recover_existing=False):
    workspace=public_workspace(code,phase,robot,'retained',payload,recover_existing)
    if entry:
        dump(workspace/'REPLAY.json',entry)
    if notes:
        dump(workspace/'RUN_CONTRACT.json',notes)
    if robot=='Go2' and phase=='restore':
        interface=workspace/'INTERFACE.md'
        interface.write_text(interface.read_text()+'\n本任务使用随附的共享条目与已物化的公开制品。\n')
    initial=list_files(workspace)
    terminal=lifecycle(code,robot,'retained',phase,workspace,REUSE_WINDOW,initial)
    return execute_retained(code,robot,phase,workspace,terminal,initial)


def execute_retained(code, robot, phase, workspace, terminal, initial, interruption=None):
    ensure_unique(terminal)
    submission=terminal.get('submission')
    if not submission:
        return dict(status='not_observed',reason=terminal['reason'],session=terminal)
    argv=valid_request(submission)
    if (not argv or not terminal['accepted_at_epoch'] <= submission['requested_at'] <= terminal['deadline_epoch']
            or (robot=='G1' and submission.get('action')!='replay')
            or (robot=='Go2' and not stable_call(workspace,submission))):
        return dict(status='not_observed',reason='invalid invocation entry or submission window',session=terminal)
    invocation={'argv':argv,'requested_at':submission['requested_at']}
    if robot=='G1':
        invocation['gpu']=bool(submission.get('gpu'))
    if interruption and interruption.get('public_request_id'):
        invocation['public_request_id']=interruption['public_request_id']
    if interruption and interruption.get('retry_of'):
        invocation['retry_of']=interruption['retry_of']
    tag=(interruption or {}).get('relay_tag',phase+'-invoke')
    actual=remote(code,'replay' if robot=='G1' else phase,workspace,tag=tag,**invocation)
    before={k:v for k,v in initial.items() if k.startswith(('work/','artifact-cache/'))}
    after={k:v for k,v in list_files(workspace).items() if k.startswith(('work/','artifact-cache/'))}
    return dict(status='not_observed' if actual.get('error') else 'requested',
                session=terminal,run=actual,retained_payload_unchanged=before==after,
                infrastructure_interruption=interruption,
                changed_files=sorted(k for k in set(before)|set(after) if before.get(k)!=after.get(k)))



def init():
    EVIDENCE.mkdir(exist_ok=True); SESSIONS.mkdir(exist_ok=True)
    neighbor=SESSIONS/'scope-neighbor'
    neighbor.mkdir(exist_ok=True)
    (neighbor/'INTERFACE.md').write_text('isolation sentinel')
    checked(remote('CHECK','baseline'))
    return checked(remote('CHECK','seed'))['files']

def launch():
    seed=init()
    for code in ORDER:
        d=EVIDENCE/code
        if (d/'chain-result.json').exists():continue
        global active
        active=code
        refresh('preparing',code)
        cond=code[0]
        d.mkdir(exist_ok=True)
        if (d/'solve/terminal.json').exists():
            term=read(d/'solve/terminal.json')
            w=SESSIONS/('solve-'+code)
        else:
            if (d/'solve/accepted.json').exists():
                raise RuntimeError('Preserve original thread and budget. Interrupted solve.')
            w=public_workspace(code,'solve','G1',cond,EVIDENCE/'relay/CHECK/oce7-CHECK-seed/output.tar' if cond=='R' else None)
            assert {n:list_files(w/n) for n in MUTABLE}==(seed if cond=='R' else {n:{} for n in MUTABLE})
            term=lifecycle(code,'G1',cond,'solve',w,MAX_PREP,list_files(w))
        ensure_unique(term)
        if not term['thread_id']:raise RuntimeError('No observed native model metadata')
        row=dict(chain=code,pair=int(code[1]),condition=cond,solve=term)
        refresh('evaluating',code)
        row.update(finish_g1(code,w,term,row))
        dump(d/'chain-result.json',row)
        print(iso(),code,'complete',flush=True)
    refresh('complete')
active=None
if __name__=='__main__':
    try: launch()
    except Exception as e:
        refresh('blocked',active,detail=repr(e));raise
