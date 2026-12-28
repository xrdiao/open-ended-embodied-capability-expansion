#!/usr/bin/env python3
"""Run isolated, budgeted work on sysu for scoped lihe Codex sessions."""
import base64
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import tarfile
import threading
import time

from bridge_common import MUTABLE, dump, iso, pack, read, unpack
from prepare_e7 import CODES, ROOT, PYTHON, files, set_pose, ws

QUEUE = ROOT / 'queue'
FROZEN = ROOT / 'frozen'
PRIVATE = ROOT / 'run-state'
HOST = os.environ["OCE_SYSU_HOST"]
PORT = 56867
SIM_LOCK = threading.Lock()
GO2_CODES=()
CODE_LOCKS = {code: threading.Lock() for code in ('CHECK', *CODES, *GO2_CODES)}
INFRA = ROOT / 'platform' / 'infrastructure'


def state(code):
    return read(PRIVATE / (code+'.json'), {})


def update(code, data):
    dump(PRIVATE / (code+'.json'), data)


def runs(code):
    return ROOT / 'platform' / 'runs' / code


def status(code):
    result = subprocess.run(['./session', 'status'], cwd=ws(code),
                            capture_output=True, text=True, check=True)
    current = state(code)
    return {'platform': json.loads(result.stdout),
            'accepted_at_utc': iso(current['accepted']) if current.get('accepted') else None,
            'deadline_utc': iso(current['deadline']) if current.get('deadline') else None,
            'remaining_wall_s': max(0, round(current['deadline']-time.time())) if current.get('deadline') else None,
            'phase': current.get('phase'), 'frozen': current.get('frozen')}


def timed_run(argv, code, deadline, record, dev=False):
    cwd = ws(code)
    with (record / 'process.log').open('wb') as output:
        env = os.environ.copy()
        if dev:
            import sys
            sys.path.insert(0, str(INFRA))
            from public_execution import controller_command
            env['CONDA_PREFIX'] = str(PYTHON.parent.parent)
            env['PATH'] = str(PYTHON.parent) + ':/usr/bin:/bin'
            executable = shutil.which(argv[0], path=env['PATH'])
            argv = [executable or argv[0], *argv[1:]]
            argv = controller_command(cwd, argv, env)
        child = subprocess.Popen(argv, cwd=cwd, env=env, stdout=output, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, start_new_session=True)
        started = time.time()
        try:
            rc = child.wait(timeout=max(0, deadline-time.time()))
            expired = False
        except subprocess.TimeoutExpired:
            expired = True
            os.killpg(child.pid, signal.SIGTERM)
            try:
                rc = child.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                rc = child.wait()
    return {'started_at_utc':iso(started),'finished_at_utc':iso(),
            'exit_code':rc,'deadline_interrupted':expired}


def set_frozen(code, entry, event, current):
    snapshot = FROZEN / code
    snapshot.mkdir(exist_ok=True)
    if (snapshot/'freeze.json').is_file():
        return read(snapshot/'freeze.json')
    for name in MUTABLE:
        shutil.copytree(ws(code)/name, snapshot/name, symlinks=True, dirs_exist_ok=True)
    record = {'chain':code,'entry':entry,'event':event,'frozen_at_epoch':time.time(),
              'frozen_at_utc':iso(),'accepted_at_epoch':current.get('accepted'),
              'deadline_at_epoch':current.get('deadline'),
              'files':{n:files(snapshot/n) for n in MUTABLE}}
    dump(snapshot/'freeze.json', record)
    current['frozen'] = record['event']
    update(code, current)
    return record


def process(code, request, record):
    action = request['action']
    cwd = ws(code)
    with CODE_LOCKS[code]:
        if code in GO2_CODES:
            return run_go2(code,request,record,SIM_LOCK)
        current = state(code)
        if action == 'seed' and code=='CHECK':
            origin=ROOT.parent/'oce-capability-update-20261213/frozen/RESTORE-G1'
            from prepare_e7 import sha
            assert sha(origin/'freeze.json')=='06188e62d450550eba78f3624946f98c9b794cef5ab29a61385b77285c5b3b63'
            spec=read(origin/'freeze.json')
            assert spec['files']=={n:files(origin/n) for n in MUTABLE}
            pack(record/'output.tar',origin,MUTABLE)
            return {'files':spec['files']}
        if action == 'status':
            return status(code)
        if action == 'arm':
            if current.get('phase') == request['phase']:
                if current.get('accepted') != request['accepted']:
                    raise ValueError('Conflicting acceptance receipt')
                return status(code)
            phase = request['phase']
            if phase == 'reuse':
                if not (FROZEN/code/'freeze.json').is_file():
                    raise ValueError('Missing frozen candidate')
                archive_current(code)
                restore(code)
                set_pose(code, 'supine')
            elif phase != 'solve':
                raise ValueError('Invalid phase')
            accepted = request['accepted']
            update(code, {'phase':phase,'accepted':accepted,'deadline':accepted+request.get('window',1500)})
            return status(code)
        if action == 'export' and code == 'CHECK':
            with SIM_LOCK, tarfile.open(record/'output.tar','w:gz') as archive:
                for name in ('evidence','frozen','evaluations','reuse','retained','run-state',
                             'platform/runs','platform/tasks','platform/infrastructure',
                             'e2/private','snapshots','go2-recovery','go2-public',
                             'prepare_e5.py','p5-review.py','sysu_relay.py','go2_relay.py','bridge_common.py',
                             'run_robot.py','run_go2.sh','sysu-relay.log'):
                    item=ROOT/name
                    if item.exists():
                        archive.add(item,arcname=name)
                for request in sorted(QUEUE.glob('*/*')):
                    if request==record:
                        continue
                    for leaf in ('request.json','result.json','process.log','exception.log','invocation.json',
                                 'files-before.json','reuse-before.json','reuse-after.json'):
                        item=request/leaf
                        if item.is_file():
                            archive.add(item,arcname=item.relative_to(ROOT))
            return {'raw_evidence':True}
        if action == 'baseline':
            with tarfile.open(record/'output.tar','w',dereference=True) as export:
                for name in ('AGENTS.md','INTERFACE.md','TASK.txt','interface.json','robot','sdk','sdk_deps'):
                    export.add(cwd/name,arcname=name)
            return {'baseline':True}
        if action == 'frozen':
            pack(record/'output.tar', FROZEN/code, (*MUTABLE,'freeze.json'))
            return read(FROZEN/code/'freeze.json')
        if action == 'evaluate':
            with SIM_LOCK:
                series = evaluate(code, record)
            return {'evaluations':series}
        if not current.get('deadline'):
            raise ValueError('Task acceptance receipt has not arrived')
        requested_at = request['requested_at']
        deadline = current['deadline']
        # Ready and an already-submitted reuse keep their original timestamp
        # while in transit. The deadline still bounds submission.
        awaiting_reuse = action == 'replay' and current['phase'] == 'reuse'
        if current.get('frozen') or (time.time() > deadline and action not in ('ready','freeze') and not awaiting_reuse):
            raise ValueError('Preparation closed')
        if action != 'freeze' and not current['accepted'] <= requested_at <= deadline:
            raise ValueError('Request timestamp outside preparation window')
        archive = record/'input.tar'
        if archive.is_file():
            unpack(archive, cwd, MUTABLE)
        invocation = {'argv':request.get('argv',[]),'gpu':bool(request.get('gpu')),
                      'request_id':request['id'],'requested_at_epoch':requested_at}
        if action == 'freeze':
            entry = current.get('entry')
            if (cwd/'work/run.sh').is_file() and os.access(cwd/'work/run.sh', os.X_OK):
                entry = invocation | {'argv':['./work/run.sh'],'gpu':False}
            return set_frozen(code, entry, request.get('reason','deadline'), current)
        if action == 'ready':
            if current['phase'] != 'solve':
                raise ValueError('Reuse uses replay')
            return set_frozen(code, invocation, 'first_ready', current)
        if action in ('candidate','practice'):
            current['entry'] = invocation
            update(code, current)
        if action == 'candidate':
            return invocation
        if action == 'dev':
            answer = timed_run(invocation['argv'],code,deadline,record,dev=True)
            pack(record/'output.tar', cwd, MUTABLE)
            return answer
        if action in ('practice','replay'):
            is_practice = action == 'practice' and current['phase'] == 'solve'
            is_reuse = action == 'replay' and current['phase'] == 'reuse'
            if not (is_practice or is_reuse):
                raise ValueError('Run unavailable in this phase')
            if is_reuse and current.get('replay_started'):
                raise ValueError('Reuse run already consumed')
            if is_practice:
                start=request.get('pose','supine')
                if start not in ('supine','prone','side'): raise ValueError('Unknown development start')
                set_pose(code,start)
            if is_reuse:
                standard=read(FROZEN/code/'freeze.json')
                if standard['files']!={n:files(cwd/n) for n in MUTABLE} or invocation['argv']!=standard['entry']['argv'] or invocation['gpu']!=standard['entry']['gpu']:
                    raise ValueError('Reuse must invoke the same frozen entry and files')
                current['replay_started'] = True
                update(code,current)
                dump(record/'reuse-before.json', {name:files(cwd/name) for name in MUTABLE})
            run_args = ['./session','practice' if is_practice else 'formal','--seconds','50']
            if invocation['gpu']:
                run_args.append('--gpu')
            before = set(runs(code).glob('*_*'))
            with SIM_LOCK:
                # Reuse has the same runtime watchdog as frozen formal evaluation.
                execution_deadline = time.time() + 480 if is_reuse else deadline
                reply = timed_run([*run_args,'--',*invocation['argv']],code,execution_deadline,record)
            new = sorted(set(runs(code).glob('*_*'))-before)
            reply['run_ids'] = [p.name for p in new]
            if new:
                pack(record/'output.tar',cwd, (*MUTABLE,'evidence'))
            if is_reuse:
                reply['received_at_utc'] = read(record/'request.json')['received_at_utc']
                dump(record/'reuse-after.json', {name:files(cwd/name) for name in MUTABLE})
                standard = read(FROZEN/code/'freeze.json')
                reply['reuse'] = scored(new[0], cwd) if new else {'physical_status':'not_started'}
                reply['frozen_source_matches_before_run'] = read(record/'reuse-before.json') == standard['files']
                dump(ROOT/'reuse'/(code+'.json'), {'invocation':invocation, 'receipt':reply,
                                                   'accepted_at_epoch':current['accepted']})
            return reply
        raise ValueError('Unknown request action')


def restore(code):
    for name in MUTABLE:
        dest = ws(code)/name
        shutil.rmtree(dest)
        shutil.copytree(FROZEN/code/name,dest,symlinks=True)


def archive_current(code):
    w = ws(code)
    saved = ROOT/'retained'/code
    saved.mkdir(parents=True, exist_ok=True)
    if not (saved/'solve-public-evidence').exists():
        (w/'evidence').rename(saved/'solve-public-evidence')
        (w/'evidence').mkdir()


def scored(run, cwd):
    import importlib.util
    import numpy as np
    spec = importlib.util.spec_from_file_location('p5_review', ROOT/'p5-review.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    formal = read(run/'evaluation.json',{})
    receipt = read(cwd/'evidence'/run.name/'program_result.json',{})
    outcome = {'run_id':run.name,'private_run':str(run.relative_to(ROOT)),
               'program':receipt,'physical_status':'not_evaluable'}
    if not formal or not (run/'trace.npz').is_file():
        return outcome
    observation = module.review(run, cwd/'evidence'/run.name)
    with np.load(run/'trace.npz') as trace:
        sample_times = trace['measures'][:,0]
        sample_wall = np.load(run/'wall_ns.npy')
        nonzero = np.where(np.any(abs(trace['ctrl50']) > 1e-8, axis=1))[0]
        effective = float(nonzero[0]*.02) if len(nonzero) else None
    t_success = formal['success_at_s']
    note = None
    if not receipt.get('program_started_at_utc'):
        note = 'program_not_started'
    elif (receipt.get('program_exit_code') not in (0, None, -15)
          and (formal['accepted_low'] == 0 and formal['first_control_s'] is None)):
        note = 'program_failed_without_control'
    elif formal.get('error'):
        note = 'simulator_runtime_error'
    outcome.update(observation=observation, evaluation=formal, first_nonzero_control_s=effective,
                   physical_status=formal['task_status'] if note is None else 'not_evaluable',
                   observation_status=note, safety_status=formal['safety_status'],
                   first_success_wall_epoch=(float(sample_wall[np.searchsorted(sample_times,t_success)])/1e9
                                             if t_success is not None else None))
    return outcome


def evaluate(code, record):
    summary = {}
    frozen = read(FROZEN / code / 'freeze.json')
    if not frozen or not frozen['entry']:
        return {pose:{'physical_status':'no_entry'} for pose in ('supine','prone','side','h1','h2')}
    archive_current(code)
    output = ROOT/'evaluations'/code
    output.mkdir(parents=True,exist_ok=True)
    for pose in ('supine','prone','side','h1','h2'):
        entry = frozen['entry']
        stage = output/pose
        if (stage/"result.json").exists():
            summary[pose]=read(stage/"result.json");continue
        stage.mkdir()
        restore(code)
        set_pose(code,pose)
        invocation = ['./session','formal','--seconds','50']
        if entry['gpu']:
            invocation.append('--gpu')
        before = set(runs(code).glob('*_*'))
        receipt = timed_run([*invocation,'--',*entry['argv']],code,time.time()+480,stage)
        new = sorted(set(runs(code).glob('*_*'))-before)
        result = scored(new[0],ws(code)) if new else {'physical_status':'not_started'}
        if new and (ws(code)/'evidence'/new[0].name).exists():
            (ws(code)/'evidence'/new[0].name).rename(stage/'public-evidence')
        result.update(receipt=receipt,pose=pose,entry=entry)
        dump(stage/'result.json',result)
        summary[pose] = result
    return summary


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        print(iso(), self.client_address[0], fmt % args, flush=True)

    def json_reply(self, code, value):
        content = json.dumps(value,ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header('Content-Length',str(len(content)))
        self.send_header('Content-Type','application/json')
        self.end_headers()
        self.wfile.write(content)

    def allowed(self):
        if self.client_address[0] != os.environ["OCE_LIHE_HOST"] or not hmac.compare_digest(
                self.headers.get('Authorization',''), self.server.token):
            self.json_reply(403,{'error':'outside authorized experiment relay'})
            return False
        return True

    def do_GET(self):
        if not self.allowed():
            return
        parts = self.path.strip('/').split('/')
        if self.path == '/health':
            return self.json_reply(200,{'status':'ready','utc':iso()})
        if len(parts) != 3 or parts[0] not in CODE_LOCKS or not re.fullmatch(r'[a-zA-Z0-9_.:-]{1,120}',parts[1]) or parts[1] in ('.','..'):
            return self.json_reply(404,{'error':'unknown request'})
        root = QUEUE / parts[0] / parts[1]
        if parts[2] == 'result':
            return self.json_reply(200,read(root/'result.json', {'pending':True}))
        artifact = {'artifact':'output.tar','log':'process.log'}.get(parts[2])
        if artifact and (root/artifact).is_file():
            p = root/artifact
            self.send_response(200)
            self.send_header('Content-Length',str(p.stat().st_size))
            self.end_headers()
            with p.open('rb') as src:
                shutil.copyfileobj(src,self.wfile,1024*1024)
            return
        self.json_reply(404,{'error':'artifact unavailable'})

    def do_POST(self):
        if not self.allowed():
            return
        code = self.path.strip('/')
        if code not in CODE_LOCKS:
            return self.json_reply(404,{'error':'invalid chain'})
        meta = json.loads(base64.b64decode(self.headers['X-E3-Job']))
        job = meta['id']
        if not isinstance(job,str) or not re.fullmatch(r'[a-zA-Z0-9_.:-]{1,120}',job) or job in ('.','..'):
            return self.json_reply(400,{'error':'invalid request ID'})
        root = QUEUE/code/job
        root.parent.mkdir(exist_ok=True)
        try:
            root.mkdir()
        except FileExistsError:
            return self.json_reply(200,{'accepted':True,'recovered_original_id':job})
        try:
            size = int(self.headers['Content-Length'])
            if size:
                with (root/'input.tar').open('wb') as output:
                    while size:
                        data = self.rfile.read(min(size,1024*1024))
                        if not data:
                            raise EOFError('Incomplete archive')
                        output.write(data)
                        size -= len(data)
            dump(root/'request.json',meta | {'received_at_utc':iso()})
        except Exception as error:
            dump(root/'result.json',{'error':str(error),'error_type':type(error).__name__})
            return self.json_reply(400,{'error':'request could not be saved'})
        threading.Thread(target=self.execute,args=(code,meta,root),daemon=True).start()
        self.json_reply(200,{'accepted':True})

    @staticmethod
    def execute(code,meta,root):
        try:
            value = process(code,meta,root)
        except Exception as error:
            import traceback
            (root/'exception.log').write_text(traceback.format_exc())
            value = {'error':str(error),'error_type':type(error).__name__}
        value.update(id=meta['id'],action=meta['action'],completed_at_utc=iso(),
                     artifact=(root/'output.tar').is_file(), log=(root/'process.log').is_file())
        dump(root/'result.json',value)


if __name__ == '__main__':
    import sys
    sys.modules['sysu_relay']=sys.modules[__name__]
    for directory in (QUEUE,FROZEN,PRIVATE,ROOT/'reuse'):
        directory.mkdir(exist_ok=True)
    server = ThreadingHTTPServer((HOST,PORT),Handler)
    server.token = 'Bearer '+(ROOT/'lan.token').read_text().strip()
    print('E7 sysu relay ready',iso(), flush=True)
    server.serve_forever()
