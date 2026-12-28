"""Validate managed CLI authentication, then the exact isolated native configuration.
Never parse or copy credential content. A thread ID is not model success.
"""
import json, os, sys, subprocess as sp, time, tempfile, signal, fcntl
from pathlib import Path
from control_r2 import DISPATCH, ROOT, read, save
def generation():
    try:
        s=(Path.home()/'.codex/auth.json').stat()
        return [s.st_ino,s.st_mtime_ns]
    except FileNotFoundError:return None

def classify(detail):
    x=str(detail).lower()
    if any(k in x for k in ('unauthoriz','unauthoris','401','refresh token','sign in again','not logged in','authentication required')):
        return 'login_required'
    if any(k in x for k in ('429','rate limit','usage limit','quota')):return 'rate_limited'
    if any(k in x for k in ('diverged','unexpected project','unexpected tool')):return 'configuration'
    return 'transport'

def profile(s):
    return 'online' if read(ROOT.parent/'SEATS.json')['seats'][s]['online'] else 'offline'

def granted(batch,s):
    a=read(batch/'runner'/'dispatch'/('ready-'+profile(s)+'.json')) or {}
    return bool(a.get('verified') and generation() and a.get('generation')==generation()
                and 0<=time.time()-a['at']<180)

def call(argv,wd):
    p=sp.Popen(argv,cwd=wd,stdout=sp.PIPE,stderr=sp.PIPE,text=True,
               errors='replace',stdin=sp.DEVNULL,start_new_session=True)
    try:out,err=p.communicate(timeout=120)
    except sp.TimeoutExpired:
        try:os.killpg(p.pid,signal.SIGKILL)
        except ProcessLookupError:pass
        p.communicate()
        return 124,'','timeout'
    return p.returncode,out,err

def check(s):
    mode=profile(s)
    record=dict(profile=mode,verified=False,at=time.time(),generation=generation())
    with tempfile.TemporaryDirectory(prefix='oce-auth-') as tmp:
        d=Path(tmp)
        # The standard first-party CLI owns refresh and persistence in its regular home.
        # The solver home remains separate, no writable credential mount.
        rc,out,err=call([str(Path.home()/'.local/bin/codex'),'exec','--ephemeral',
            '--ignore-user-config','--ignore-rules','--skip-git-repo-check','--json',
            '--sandbox','read-only','-m','gpt-6.2-sol','-c','model_reasoning_effort="high"',
            '-c','service_tier="default"','-c','features.shell_tool=false',
            '-c','web_search="disabled"','Reply exactly OCE_READY_42. No tools.'],d)
        rows=[]
        for line in out.splitlines():
            try:rows.append(json.loads(line))
            except ValueError:pass
        if rc or not any(r.get('type')=='turn.completed' for r in rows) or not any(
            r.get('type')=='item.completed' and r.get('item',{}).get('type')=='agent_message'
            and r['item'].get('text','').strip()=='OCE_READY_42' for r in rows):
            return dict(record,stage='host',reason=classify(out+err),generation=generation())
        gen=generation()
        w=d/('check01' if mode=='offline' else 'check02')
        w.mkdir();(w/'TASK.txt').write_text('Authentication preflight only.')
        ch=d/'channel'
        rc,out,err=call([sys.executable,'-B',str(ROOT/'native.py'),str(w),str(ch),'A0','--probe'],d)
        a=read(ch/'terminal.json') or {}
        if rc or a.get('status')!='verified' or a.get('reply')!='OCE_READY_42' or gen!=generation():
            return dict(record,stage='isolated',reason=classify(str(a)+err),generation=gen)
        return dict(record,verified=True,stage='isolated',settings=a['settings'],at=time.time(),
                    generation=gen,reply=a['reply'])

def run(seat):
    DISPATCH.mkdir(exist_ok=True)
    with (ROOT.parent.parent/'.oce-model-preflight.lock').open('a') as f:
        fcntl.flock(f,fcntl.LOCK_EX)
        r=check(seat)
        save(DISPATCH/('ready-'+profile(seat)+'.json'),r)
        return r
if __name__=='__main__':
    os.umask(0o077)
    result=run(sys.argv[1])
    print(json.dumps(result))
    sys.exit(0 if result['verified'] else 2)
