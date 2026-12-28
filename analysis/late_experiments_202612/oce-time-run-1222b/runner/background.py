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
        if path.startswith('/archive/'):return {'sha256':sha}
        seat=data['seat'];assert seat in PLAN
        launched=read(marker(seat,'start'))['launched']
        deadline=launched+SEATS['seats'][seat]['seconds']
        if path=='/device':
            if time.time()>=deadline:return {'public':dict(error='Time elapsed',accepted=False)}
            try:
                a=subprocess.run([str(BASE/'.venv/bin/python'),'-B','local_device.py'],cwd=BASE,
                       input=json.dumps(data),capture_output=True,text=True,timeout=max(1,deadline-time.time()))
                if a.returncode:raise ValueError(a.stderr[-1500:])
                out=json.loads(a.stdout)
            except Exception as exc:
                note(seat,'local_error',detail=str(exc)[:1600])
                out=dict(error='Device operation error',accepted=False)
            return dict(public=out,receipt=data['index'])
        if path=='/finish':
            a=subprocess.run([str(BASE/'.venv/bin/python'),'-B','local_device.py'],cwd=BASE,input=json.dumps(dict(seat=seat,operation='_close')),capture_output=True,text=True,timeout=300)
            if a.returncode:note(seat,'seal_error',detail=a.stderr[-1000:])
            save(marker(seat,'sealed'),dict(at=time.time(),rc=a.returncode))
        return dict(deadline=deadline,deadline_closed=time.time()>=deadline,
                    sealed=marker(seat,'sealed').exists(),frozen=(BASE/'frozen'/(seat+'.json')).exists(),
                    no_entrypoint=not (BASE/'frozen'/(seat+'.json')).exists(),active_requests=0)

def invoke(op,seat,data=None):
    process=subprocess.run([sys.executable,"-B",str(ROOT/"control_r2.py"),op,seat],
                           input=json.dumps(data),text=True,capture_output=True,check=True,timeout=110)
    return json.loads(process.stdout)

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

def block(reason,seat):
    old=read(DISPATCH/'pause.json') or {}
    gen=guard.generation()
    n=(old.get('count',0) if old.get('generation')==gen and old.get('reason')==reason else 0)+1
    delays=[12,45,120]
    if reason=='login_required':
        # Give a managed refresh one chance. After a failed real probe wait for sign-in.
        wait=None
    elif reason=='configuration' or n>len(delays):
        wait=None
    else:
        wait=delays[n-1] if reason!='rate_limited' else [60,300,900][n-1]
    x=dict(reason=reason,seat=seat,count=n,generation=gen,retry_at=time.time()+wait if wait else None)
    save(DISPATCH/'pause.json',x)
    note(seat,'admission_paused',**{k:v for k,v in x.items() if k!='seat'})

def ready_for(seat):
    pause=read(DISPATCH/'pause.json') or {}
    if pause and pause.get('reason')=='user_requested':return False
    if pause and pause['generation']==guard.generation() and (
        not pause['retry_at'] or time.time()<pause['retry_at']):return False
    check=DISPATCH/'check.json'
    prev=read(check)
    if prev and alive_check(prev['pid']):return False
    if prev:
        check.unlink()
        verdict=read(DISPATCH/('ready-'+guard.profile(prev['seat'])+'.json')) or {}
        if not verdict.get('verified') or verdict.get('at',0)<prev['began']:
            block(verdict.get('reason','transport'),prev['seat'])
            return False
        (DISPATCH/'pause.json').unlink(missing_ok=True)
        note(prev['seat'],'model_reply_verified',settings=verdict['settings'])
        return guard.granted(ROOT.parent,seat)
    if not pause and guard.granted(ROOT.parent,seat):return True
    started=time.time()
    with (DISPATCH/'checks.log').open('a') as log:
        p=subprocess.Popen([sys.executable,'-B',str(ROOT/'guard.py'),seat],stdout=log,
                         stderr=log,stdin=subprocess.DEVNULL)
    children[p.pid]=p
    save(check,dict(pid=p.pid,seat=seat,began=started))
    note(seat,'model_check_started')
    return False

children={}
def alive_check(pid):
    if pid in children:
        if children[pid].poll() is None:return True
        del children[pid]
        return False
    from control_r2 import alive
    return alive(pid)

def defer(seat,local):
    ch=ROOT/'channels'/seat
    assert not local['live'] and not local['pending'] and not marker(seat,'admitted').exists()
    assert not any(ch.glob('request-*.json')) and not (local.get('terminal') or {}).get('calls')
    why=guard.classify(local.get('terminal'))
    prev=read(marker(seat,'retry')) or {}
    n=1+(prev.get('n',0) if prev.get('generation')==guard.generation() else 0)
    dest=DISPATCH/'attempts'/seat/str(time.time_ns())
    dest.mkdir(parents=True)
    save(marker(seat,'retry'),dict(reason=why,n=n,generation=guard.generation(),saved=str(dest)))
    for path in (ch,DISPATCH/f'{seat}.launch.log',marker(seat,'start')):
        if path.exists():path.rename(dest/path.name)
    (DISPATCH/('ready-'+guard.profile(seat)+'.json')).unlink(missing_ok=True)
    note(seat,'no_device_attempt_preserved',reason=why,attempt=n)
    if n>=3 or why=='configuration':block('configuration' if why!='login_required' else why,seat)
    elif why!='login_required':block(why,seat)

def observe(peer,seat):
    channel=ROOT/'channels'/seat
    local=inspect(seat,channel)
    admitted=marker(seat,'admitted')
    if not admitted.exists():
        if local['live'] and not local['pending'] and not local['turns']:
            if time.time()-local['start']['launched']>3600 and not (channel/'stop').exists():
                (channel/'stop').write_text('development wall budget elapsed')
            return
        term=local.get('terminal') or {}
        if not local['live'] and not local['pending'] and term.get('status')!='completed' and not local["turns"] and not term.get('calls') and not any(channel.glob('request-*.json')):
            defer(seat,local)
            return
        # Idempotent remote admit happens only when a genuine turn needs the device.
        record=dict(at=time.time(),concurrency=2,manifest=FROZEN,launched=local['start']['launched'])
        state=peer.post('/admit',dict(seat=seat,record=record))
        save(admitted,record)
        if local['turns']:
            save(marker(seat,'identity'),dict(session=local['session'],turn=local['turns'][0],seen_at=time.time(),web_search=SEATS['seats'][seat]['web_search']))
        note(seat,'device_requested' if local['pending'] else 'no_device_completion')
    # A successful native shell invocation is tool evidence even before the first robot call.
    firsttool=marker(seat,'first_tool')
    if not firsttool.exists() and (channel/'native.jsonl').is_file():
        for l in (channel/'native.jsonl').read_text().splitlines():
            try:z=json.loads(l)
            except ValueError:continue
            it=z.get('params',{}).get('item',{})
            if z.get('type')=='item/completed' and ((it.get('type')=='commandExecution' and it.get('exitCode')==0) or (it.get('type')=='webSearch' and it.get('results'))):
                save(firsttool,dict(at=z['at'],kind=it['type'],id=it['id']))
                break
    for item in local['pending']:
        transfer_device(peer,seat,item)
        ack=read(channel/('response-'+item['index']+'.json')) or {}
        if not marker(seat,'running').exists() and ack.get('receipt',{}).get('receipt') and ack.get('accepted',True) and not ack.get('error'):
            save(marker(seat,'running'),dict(at=time.time(),receipt=ack['receipt']))
            note(seat,'first_device_receipt',request=ack.get('request'))
    state=peer.post('/state',dict(seat=seat))
    if local['live'] and time.time()>=min(local['start']['launched']+3600,state['deadline']):
        subprocess.run([sys.executable,'-B',str(ROOT/'control_r2.py'),'stop',seat,
                        'Original solve budget elapsed'],capture_output=True,timeout=10,check=True)
    complete(peer,seat,local,state)

def choose():
    closed={s for s in PLAN if marker(s,'closed').exists()}
    if len(closed)==len(PLAN):return 'DONE'
    active=[s for s in PLAN if s not in closed and marker(s,'start').exists()]
    if len(active)>=2:return None
    other=0
    for cmd in Path('/proc').glob('[0-9]*/cmdline'):
        try:args=cmd.read_bytes().split(b'\0')
        except OSError:continue
        if any(b'/atest/oce-' in arg and arg.endswith(b'/runner/native.py') and not arg.startswith(bytes(ROOT)+b'/') for arg in args[:5]):other+=1
    if len(active)+other>=2:return None
    for seat in PLAN:
        if seat in closed or seat in active:continue
        entry=SEATS['seats'][seat]
        if any(SEATS['seats'][t]['phase']<entry['phase'] and t not in closed for t in PLAN):return None
        if entry['prior'] and not (BASE/'frozen'/(entry['prior']+'.json')).exists():
            invoke("close",seat,dict(classification="predecessor_missing",seat=seat,closed=time.time()))
            return None
        return seat

def cycle(peer):
    active=[s for s in PLAN if marker(s,'start').exists() and not marker(s,'closed').exists()]
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        work={pool.submit(observe,peer,s):s for s in active}
        for f in concurrent.futures.as_completed(work):
            try:f.result()
            except Exception as exc:note(work[f],'coordinator_retry',error=repr(exc))
    seat=choose()
    if seat=='DONE':return True
    if seat and ready_for(seat):
        remote=peer.post('/health',{'scope':'pilot'})
        if remaining_kb()>=3000000 and remote['memory_available_kb']>=5000000:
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
        save(DISPATCH/'background.json',dict(pid=os.getpid(),started=time.time(),lanes=2,global_cap=2,order=PLAN))
        while True:
            try:
                if cycle(peer):
                    statuses={s:read(marker(s,'closed'))['classification'] for s in PLAN}
                    save(DISPATCH/'DEVELOPMENT_COMPLETE.json',dict(at=time.time(),statuses=statuses))
                    with (BASE/'log'/'formal.log').open('a') as out:
                        rc=subprocess.call([str(BASE/'.venv/bin/python'),'-Bu','finish.py'],cwd=BASE,stdout=out,stderr=out)
                    save(DISPATCH/'BATCH_TERMINAL.json',dict(at=time.time(),statuses=statuses,formal_returncode=rc))
                    if rc:raise SystemExit(rc)
                    return
            except Exception as exc:note('batch','coordinator_retry',error=repr(exc))
            time.sleep(1.0)
if __name__=='__main__':main()
