import concurrent.futures
import fcntl
import hashlib
import http.client
import json
import os
from pathlib import Path
import ssl
import subprocess
import sys
import tarfile
import time

import guard
from control_r2 import PLAN, ROOT, DISPATCH, inspect, note, read, save

FROZEN="manifest.sha256"
PRIVATE=ROOT/"private-link"

BASE=ROOT.parent
from control_r2 import SEATS
class Peer:
    def __init__(self):
        assert read(ROOT/'local.json')=={'transport':'lihe','mode':'standalone'}
    def post(self,path,data=None,archive=None,sha=None):
        if path=='/health':return {'memory_available_kb':remaining_kb(),'transport':'local'}
        raise KeyError(path)

def remaining_kb():
    with Path("/proc/meminfo").open() as stream:
        return int(next(line.split()[1] for line in stream if line.startswith("MemAvailable:")))

def transfer_device(peer,seat,item):
    idx,args=item["index"],item["args"]
    request=args.get("request")
    op=args.get("operation")
    channel=ROOT/"channels"/seat
    if (channel/f"response-{idx}.json").exists():
        return
    payload=dict(seat=seat,index=idx,operation=op,request=request,command=args.get("command",""))
    first=None
    lookup=None
    try:
        first=peer.post("/device",payload)
    except (OSError,RuntimeError,ValueError) as exc:
        lookup_error=str(exc)
    else:
        lookup_error=None
    if first is None:
        try:
            lookup=peer.post("/device",dict(payload,operation="result",command="",lookup=True))
        except (OSError,RuntimeError,ValueError) as exc:
            lookup_error=str(exc)
    raw=(first or lookup or {}).get("public",{})
    if first is None and (not raw or raw.get("accepted") is False):
        raw=dict(error="Original device receipt unresolved. Query result using this request ID.",
                 pending=request)
    public={**raw,"request":raw.get("request",request),
            "receipt":{"transport":"lihe local","receipt":(first or lookup or {}).get("receipt"),
                       "original_request":request}}
    if lookup:
        public["lookup_receipt"]=lookup.get("receipt")
    data=dict(public=public,audit=dict(first=first,lookup=lookup,lookup_error=lookup_error))
    subprocess.run([sys.executable,"-B",str(ROOT/"control_r2.py"),"deliver",seat,idx],
                   input=json.dumps(data,ensure_ascii=False),text=True,
                   capture_output=True,check=True,timeout=15)

def archive(peer,seat,info):
    path=DISPATCH/f"{seat}.tar.gz"
    if not path.exists():
        tmp=path.with_suffix(".tmp")
        with tarfile.open(tmp,"w:gz") as stream:
            stream.add(ROOT/"channels"/seat,arcname=seat,
                       filter=lambda item: item if "session" not in Path(item.name).parts and Path(item.name).name!="auth.json" else None)
        tmp.replace(path)
    digest=hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b""):
            digest.update(chunk)
    sha=digest.hexdigest()
    receipt=peer.post("/archive/"+seat,archive=path,sha=sha)
    assert receipt["sha256"]==sha
    return dict(**receipt,local=str(path),thread=(info.get("session") or {}).get("thread"),
                turns=info["turns"],terminal=info["terminal"])

def complete(peer,seat,native,state):
    if native["live"] or state["active_requests"]:
        return
    if not state["frozen"] and not state.get("sealed"):
        peer.post("/finish",dict(seat=seat))
        return
    if state["frozen"]:
        classification="frozen"
    elif not state.get("sealed") and state["deadline"] and not state["deadline_closed"]:
        return
    elif (native["terminal"] or {}).get("status")=="completed" or (
        state["deadline_closed"] and state["no_entrypoint"] and native["session"] and
        (ROOT/"channels"/seat/"stop").is_file()):
        classification="valid_no_delivery"
    else:
        classification="facility_missing"
    term=native.get('terminal') or {}
    if term.get('status')!='completed' and guard.classify(term)=='login_required':
        classification='auth_interrupted_after_device'
    bundle=archive(peer,seat,native)
    record=dict(seat=seat,classification=classification,closed=time.time(),native=bundle,lihe=state)
    save(DISPATCH/f"{seat}.acceptance.json",record)
    peer.post("/close",dict(seat=seat,record=record))
    invoke("close",seat,record)

def marker(s,kind):
    return DISPATCH/f'{s}.{kind}.json'


APPLE=BASE/'apple'
children={}
def occupied():
    ext=[s for s in ('S01','S02','S03') if not (BASE/'storage/seats'/s/'native/terminal.json').exists()]
    p=subprocess.run(['ps','-C','codex','-o','args='],capture_output=True,text=True)
    if p.returncode not in (0,1):raise RuntimeError('occupancy unavailable')
    live=sum('codex app-server' in l and '--listen' not in l for l in p.stdout.splitlines())
    return dict(storage=ext,live_servers=live,in_use=max(len(ext),live),cap=2)
def ready_for(seat):
    usage=occupied()
    status={'next':seat,**usage}
    if read(DISPATCH/'occupancy.json')!=status:
        save(DISPATCH/'occupancy.json',status);note(seat,'capacity_check',**usage)
    return usage['in_use']<2 and not (DISPATCH/'pause.json').exists() and guard.generation() is not None
def invoke(op,seat,data=None):
    assert op=='start' and seat in PLAN
    with (DISPATCH/'controller.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        if marker(seat,'start').exists() or (APPLE/'runs'/seat).exists():return
        subprocess.run(['sha256sum','--quiet','-c','SHA256SUMS'],cwd=APPLE,check=True)
        usage=occupied()
        if usage['in_use']>=2 or (DISPATCH/'pause.json').exists():return
        start=dict(seat=seat,launched=time.time(),usage=usage)
        save(marker(seat,'start'),start)
        env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',LP_NUM_THREADS='1',MUJOCO_GL='osmesa',PYTHONDONTWRITEBYTECODE='1')
        with (APPLE/'logs'/f'{seat}.log').open('xb') as f:
            p=subprocess.Popen(['nice','-n','5','./isolate.sh',seat],cwd=APPLE,env=env,stdin=subprocess.DEVNULL,stdout=f,stderr=f)
        children[seat]=p
        start['pid']=p.pid;save(marker(seat,'start'),start);note(seat,'start',**usage)
def observe(peer,seat):
    p=APPLE/'runs'/seat
    if not marker(seat,'running').exists() and any((p/'codex').glob('response-*.json')):
        save(marker(seat,'running'),dict(at=time.time(),identity=read(p/'codex/readback.json')))
    if seat in children and children[seat].poll() is None:return
    c=read(p/'closed.json')
    if c:
        save(marker(seat,'closed'),dict(classification=c['status'],record=c,at=time.time()))
        note(seat,'closed',**c)
    elif seat in children:
        save(DISPATCH/'pause.json',dict(reason='process exit without closure',seat=seat,rc=children[seat].returncode))
def choose():
    closed={s for s in PLAN if marker(s,'closed').exists()}
    if len(closed)==len(PLAN):return 'DONE'
    active=[s for s in PLAN if s not in closed and marker(s,'start').exists()]
    if len(active)>=1:return None
    for seat in PLAN:
        if seat in closed or seat in active:continue
        entry=SEATS['seats'][seat]
        if PLAN.index(seat)>0 and not all(t in closed for t in PLAN[:PLAN.index(seat)]):return None
        if entry['prior'] and not (BASE/'frozen'/(entry['prior']+'.json')).exists():
            invoke("close",seat,dict(classification="predecessor_missing",seat=seat,closed=time.time()))
            return None
        return seat

def cycle(peer):
    active=[s for s in PLAN if marker(s,'start').exists() and not marker(s,'closed').exists()]
    with concurrent.futures.ThreadPoolExecutor(max_workers=1) as pool:
        work={pool.submit(observe,peer,s):s for s in active}
        for f in concurrent.futures.as_completed(work):
            try:f.result()
            except Exception as exc:note(work[f],'coordinator_retry',error=repr(exc))
    seat=choose()
    if seat=='DONE':return True
    if seat and ready_for(seat):
        remote=peer.post('/health',{'scope':'pilot'})
        if remaining_kb()>=4000000 and remote['memory_available_kb']>=4500000:
            invoke('start',seat)
    return False

def main():
    os.umask(0o077)
    peer=Peer()
    if len(sys.argv)>1 and sys.argv[1]=='health':
        print(json.dumps(peer.post('/health',{'scope':'pilot'})))
        return
    with (DISPATCH/'daemon.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        peer.post('/health',{'scope':'pilot'})
        save(DISPATCH/'background.json',dict(pid=os.getpid(),started=time.time(),lanes=1,global_cap=2,order=PLAN))
        while True:
            try:
                if cycle(peer):
                    statuses={s:read(marker(s,'closed'))['classification'] for s in PLAN}
                    save(DISPATCH/'DEVELOPMENT_COMPLETE.json',dict(at=time.time(),statuses=statuses))
                    rc=0
                    save(DISPATCH/'BATCH_TERMINAL.json',dict(at=time.time(),statuses=statuses,evaluation='inline'))
                    if rc:raise SystemExit(rc)
                    return
            except Exception as exc:note('batch','coordinator_retry',error=repr(exc))
            time.sleep(4.0)
if __name__=='__main__':main()

