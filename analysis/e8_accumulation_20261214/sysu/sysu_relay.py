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
from cases import R as ROOT,P,stage,robot,goal,sha
from judge import evaluate
from bridge_common import MUTABLE, dump, iso, pack, read, unpack
import hashlib
PYTHON=Path('/home/sysu/miniforge3/envs/franka_ros/bin/python')
CODES=[f'{arm}{rep}{i}' for arm in 'ON' for rep in 'AB' for i in range(1,9)]+['XY1','XY5']
def ws(code):return P/'workspaces'/robot(int(code[-1]))/code
def files(path):return {str(f.relative_to(path)):sha(f) for f in sorted(path.rglob('*')) if f.is_file() and not f.is_symlink() and '__pycache__' not in f.parts}
QUEUE = ROOT / 'queue'
FROZEN = ROOT / 'frozen'
PRIVATE = ROOT / 'run-state'
HOST = os.environ["OCE_SYSU_HOST"]
PORT = 56877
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



def run_trial(code,k,folder,entry):
    t=int(code[-1])
    w=stage(code,t,k)
    before=set(runs(code).glob('formal_*'))
    argv=['./session','formal','--seconds','50']+(['--gpu'] if entry['gpu'] else [])+['--']+entry['argv']
    start=time.time()
    res=timed_run(argv,code,start+480,folder)
    new=set(runs(code).glob('formal_*'))-before
    if len(new)!=1:return dict(task='MISSING',case=k,receipt=res,infrastructure='no unique launch',safety={'status':'INSUFFICIENT_TELEMETRY'})
    run=new.pop()
    public=w/'evidence'/run.name
    if public.exists():public.rename(folder/'public')
    try:
        row=evaluate(run,t,k)
    except Exception as e:
        row=dict(task='MISSING',case=k,run=run.name,infrastructure=repr(e),safety={'status':'INSUFFICIENT_TELEMETRY'})
    row.update(receipt=res,started=start,closed=time.time())
    return row

def process(code,request,record):
    with CODE_LOCKS[code]:
        action=request['action'];t=int(code[-1]);w=ws(code)
        current=state(code)
        if action=='baseline':
            stage(code,t,0)
            with tarfile.open(record/'output.tar','w',dereference=True) as out:
                for name in ['robot','sdk','sdk_deps','INTERFACE.md']:
                    out.add(w/name,arcname=name)
                if code[0]=='O' and t==1:out.add(ROOT/'oce/work/skills',arcname='work/skills')
            return {'goal':goal(t)}
        if action=='arm':
            if current:raise ValueError('Already accepted')
            accepted=request['accepted']
            update(code,dict(phase='solve',accepted=accepted,deadline=accepted+1200))
            return status(code)
        if action=='status':return status(code)
        if not current:raise ValueError('Not accepted')
        if action=='evaluate':
            snap=read(FROZEN/code/'freeze.json');entry=snap['entry']
            results=[]
            archive_current(code)
            for k in ([1,2] if code[1]!='B' else [2,1]):
                folder=ROOT/'evaluations'/code/str(k)
                if not (folder/'result.json').is_file():
                    folder.mkdir(parents=True)
                    restore(code)
                    assert {n:files(w/n) for n in MUTABLE}==snap['files']
                    with SIM_LOCK:
                        r=run_trial(code,k,folder,entry) if entry else dict(case=k,task='NO_ENTRY',safety={'status':'INSUFFICIENT_TELEMETRY'})
                    dump(folder/'result.json',r)
                results.append(read(folder/'result.json'))
            return dict(evaluations=results)
        if action=='retest':
            frozen=read(FROZEN/code/'freeze.json')
            entry=frozen['entry']
            initial=read(QUEUE/code/('oce8-'+code+'-evaluate')/'result.json')['evaluations']
            k=next((r['case'] for r in initial if r['task']=='PASS'),initial[0]['case'])
            final=FROZEN/(code[:2]+'8')
            if code.startswith('XY'):final=FROZEN/code
            for n in MUTABLE:
                shutil.rmtree(w/n);shutil.copytree(final/n,w/n,symlinks=True)
            assert {n:files(w/n) for n in MUTABLE}==read(final/'freeze.json')['files']
            with SIM_LOCK:
                r=run_trial(code,k,record,entry) if entry else dict(case=k,task='NO_ENTRY',safety={'status':'INSUFFICIENT_TELEMETRY'})
            return dict(retest=r)
        if current.get('frozen'):raise ValueError('Frozen')
        if action!='freeze' and not current['accepted']<=request['requested_at']<=current['deadline']:raise ValueError('Outside window')
        if (record/'input.tar').is_file():unpack(record/'input.tar',w,MUTABLE)
        invocation=dict(argv=request.get('argv'),gpu=bool(request.get('gpu')))
        if action in ['freeze','ready']:
            return set_frozen(code,invocation if action=='ready' else current.get('entry'),'first_ready' if action=='ready' else request.get('reason','deadline'),current)
        if action in ['candidate','practice']:
            current['entry']=invocation;update(code,current)
        if action=='candidate':return invocation
        if action=='dev':
            result=timed_run(invocation['argv'],code,current['deadline'],record,dev=True)
            pack(record/'output.tar',w,MUTABLE)
            return result
        if action=='practice':
            stage(code,t,0)
            argv=['./session','practice','--seconds','30']+(['--gpu'] if invocation['gpu'] else [])+['--']+invocation['argv']
            with SIM_LOCK:result=timed_run(argv,code,current['deadline'],record)
            pack(record/'output.tar',w,(*MUTABLE,'evidence'))
            return result
        raise ValueError('Unknown action')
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
    print('E8 sysu relay ready',iso(), flush=True)
    server.serve_forever()
