#!/usr/bin/env python3
"""Start a genuinely fresh scoped Codex CLI session using the verified E2 profile."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from bridge_common import dump

ROOT = Path(__file__).resolve().parent.parent
CONTEXT_ASSET = '/home/lihe/.codex/tmp/arg0-linux'
CLI = '/home/lihe/.local/bin/codex'
NATIVE_SHELL = '/home/lihe/.vscode/extensions/openai.chatgpt-26.1123.101703-linux-x64/bin/linux-x86_64/codex'


def policy(workspace):
    write_profile = {
        ':minimal':'read',str(workspace):'write','/tmp':'write',
        CONTEXT_ASSET:'read',NATIVE_SHELL:'read',
        '/tmp/go2-ort':'deny','/tmp/go2-local-check':'deny','/tmp/go2-check-bus.jpg':'deny'}
    path_config = 'permissions.oce-sample.filesystem={' + ', '.join(
        json.dumps(k)+'='+json.dumps(v) for k,v in write_profile.items()) + '}'
    return ['-c','approval_policy="never"','-c','default_permissions="oce-sample"',
            '-c',path_config,'-c','permissions.oce-sample.network.enabled=true']


def thread_from_log(path):
    found=set()
    if path.is_file():
        with path.open() as stream:
            for line in stream:
                try:
                    event=json.loads(line)
                except ValueError:
                    continue
                if event.get('type')=='thread.started' and event.get('thread_id'):
                    found.add(event['thread_id'])
    return list(found)


def run(args):
    workspace=ROOT/'sessions'/f'{args.phase}-{args.chain}'
    out=ROOT/'evidence'/args.chain/f'native-{args.phase}'
    out.mkdir(parents=True,exist_ok=True)
    prompt=out/'prompt.txt'
    opened=time.time()
    cutoff=args.cutoff or opened+1500
    origin=args.origin or opened
    if cutoff<=opened:
        raise ValueError('The original solve deadline has passed')
    budget=float(cutoff-opened)
    spec={
        'task_id':args.id,'client_request_id':args.id,'app':'codex','model':'gpt-6.2-sol',
        'reasoning_effort':'high','service_tier':'default',
        'workspace':str(workspace),'accepted_epoch':origin,'process_start_epoch':opened,
        'deadline_epoch':cutoff,'initial_remaining_wall_s':budget,
        'workspace_profile':'E2 restricted CLI, fresh exec (no resume)',
        'platform_bridge':'same as E3 public session CLI'}
    dump(out/'start.json',spec)
    events=out/'events.jsonl'
    errors=out/'stderr.log'
    argv=[CLI,'exec','--ignore-user-config','--ignore-rules',*policy(workspace),
          '-c','web_search="live"','-c','model_reasoning_effort="high"','-c','service_tier="default"',
          '--skip-git-repo-check','--json','--color','never','-m','gpt-6.2-sol','-']
    with events.open('xb') as stdout,errors.open('xb') as stderr,prompt.open('rb') as stdin:
        active=subprocess.Popen(argv,cwd=workspace,stdin=stdin,stdout=stdout,stderr=stderr,
                                start_new_session=True)
        spec['pid']=active.pid
        dump(out/'start.json',spec)
        try:
            rc=active.wait(timeout=max(0,cutoff-time.time()))
            timed_out=False
        except subprocess.TimeoutExpired:
            timed_out=True
            os.killpg(active.pid,signal.SIGTERM)
            try:
                rc=active.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(active.pid,signal.SIGKILL)
                rc=active.wait()
    dump(out/'terminal.json',spec|{'finish_epoch':time.time(),'exit_code':rc,'deadline_hit':timed_out,
                                    'thread_ids':thread_from_log(events),'stderr_path':str(errors),
                                    'event_path':str(events)})


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=('run','probe'))
    parser.add_argument('chain')
    parser.add_argument('phase',choices=('solve','reuse','prep'))
    parser.add_argument('id')
    parser.add_argument('--origin',type=float)
    parser.add_argument('--cutoff',type=float)
    options=parser.parse_args()
    if options.mode=='run':
        run(options)
    else:
        w=ROOT/'sessions'/f'{options.phase}-{options.chain}'
        command=[CLI,*policy(w),'sandbox','--','/bin/bash','-c',
                 'test -r TASK.txt && test ! -r ../../RESEARCH_PLAN.md && test ! -r ../solve-N1/TASK.txt && printf "public scope verified\\n"']
        raise SystemExit(subprocess.run(command,cwd=w).returncode)
