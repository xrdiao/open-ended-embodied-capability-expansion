"""sysu scheduling overlay for the frozen coordinators and evaluators."""
import os, sys, time, subprocess, signal, threading, json, uuid, tempfile
from pathlib import Path
from http.server import ThreadingHTTPServer
from types import SimpleNamespace
from public_host import M,R,command,probe
sys.path[:0]=[str(M/'harness'),str(R)]
import coordinator as c, lihe_relay as relay, sysu_relay as sim
from bridge_common import iso,read,dump,unpack
B=7 if 'oce-e7-' in R.name else 8
assert R==Path(f'/home/sysu/atest/oce-e{B}-20261214') and c.ROOT==M and sim.ROOT==R
E=M/'evidence'
active=None
last_contact=0
class Local:
    """Use the original Handler.execute, with local artifacts and original IDs."""
    def submit(self,code,meta,bundle):
        d=sim.QUEUE/code/meta['id']
        d.parent.mkdir(exist_ok=True)
        if not d.exists():
            d.mkdir()
            if bundle:os.link(bundle,d/'input.tar')
            dump(d/'request.json',dict(meta,received_at_utc=iso()))
            sim.Handler.execute(code,meta,d)
        if not (d/'result.json').is_file():raise RuntimeError('Existing job lacks a receipt: '+str(d))
        return read(d/'result.json')
    def fetch(self,path,target):
        code,key,kind=path.strip('/').split('/')
        src=sim.QUEUE/code/key/('process.log' if kind=='log' else 'output.tar')
        if not target.exists():os.link(src,target)

def sync_output(archive,ws,names):
    # Existing open logs must retain their inodes. Only apply remote changes.
    with tempfile.TemporaryDirectory(dir=M) as t:
        tmp=Path(t)
        unpack(archive,tmp,names)
        for p in tmp.rglob('*'):
            q=ws/p.relative_to(tmp)
            if not q.resolve().is_relative_to(ws):raise ValueError('non-public destination')
            if p.is_symlink():
                # data-filter extraction has already validated archive links.
                if not (q.parent/os.readlink(p)).resolve().is_relative_to(ws):raise ValueError('non-public link')
                if q.is_symlink() and os.readlink(p)==os.readlink(q):continue
                if not q.exists() or q.lstat().st_mtime_ns<=archive.with_name('input.tar').stat().st_mtime_ns:p.replace(q)
                continue
            if q.is_symlink():raise ValueError('destination changed to a link')
            if p.is_dir():q.mkdir(exist_ok=True)
            elif not q.exists() or (q.stat().st_mtime_ns<=archive.with_name('input.tar').stat().st_mtime_ns and relay.digest(p)!=relay.digest(q)):
                p.replace(q)
def spawn(ws,cmd,log,offline=False):
    with log.open('xb') as f:
        return subprocess.Popen(command(ws,cmd,offline),stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True,cwd=ws)
class Turn:
    def __init__(self,cmd,cwd,stdout,stderr,stdin,start_new_session):
        global active
        self.ws=cwd; self.out=Path(stdout.name).parent
        self.pid=None;self.returncode=None;self.identity=None;self.jobs={};self.requests={};self.workers=[]
        code,phase,turn=self.out.parts[-3:]
        resume=cmd[-2] if cmd[-3]=='resume' else None
        old=read(self.out.parent/f'turn-{int(turn[-2:])-1:02d}/identity.json',{}).get('context',{}).get('turn_id')
        deadline=sim.state(code)['deadline']
        self.ticket=dict(uid=uuid.uuid4().hex,code=code,phase=phase,turn=turn,workspace=cwd.name,
             resume=resume,previous_turn=old,deadline=deadline,prompt=stdin.read().decode()+
             '\n执行环境已迁至 sysu。所有文件读写、命令和 ./session 只通过 oce 的 sysu_exec 在当前公开工作区执行。长命令用 sysu_poll 取回结果。禁止在 lihe 本地运行命令。')
        dump(self.out/'ticket.json',self.ticket)
        print(iso(),'waiting for lihe Codex',code,phase,turn,flush=True)
        active=self
    def poll(self):
        if self.returncode is not None and not self.identity:raise RuntimeError('CLI exited before verified thread. Preserve acceptance')
        if time.time()-last_contact>35:raise RuntimeError('Lost Codex link')
        return self.returncode
    def close(self):
        global active
        active=None
        for p in self.workers+[v[0] for v in self.jobs.values()]:
            if p.poll() is None:
                try:os.killpg(p.pid,signal.SIGTERM)
                except ProcessLookupError:pass
        for p in self.workers+[v[0] for v in self.jobs.values()]:
            try:p.wait(timeout=3)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        dump(self.out/'sysu-jobs.json',{k:dict(pid=p.pid,rc=p.returncode) for k,(p,_) in self.jobs.items()})
    def call(self,key,v):
        if uuid.UUID(key).hex!=key or not self.identity:return
        if key not in self.requests:
            args=v['arguments']
            if v['name']=='sysu_exec':
                ident=key
                f=self.out/(key+'.log')
                dump(self.out/(key+'.call.json'),dict(v,epoch=time.time()))
                self.jobs[key]=(spawn(self.ws,args['command'],f),f)
            elif v['name']=='sysu_poll':ident=args.get('job')
            else:return {'error':'unsupported operation'}
            self.requests[key]=(ident,time.time()+min(45,max(0,float(args.get('wait_s',8)))))
        ident,until=self.requests[key]
        if ident not in self.jobs:return {'error':'unknown job in this turn'}
        p,f=self.jobs[ident]
        if p.poll() is None and time.time()<until:return
        with f.open('rb') as stream:
            size=f.stat().st_size
            if size>42000:stream.seek(size-42000)
            text=stream.read().decode(errors='replace')
        return dict(job=ident,exit_code=p.returncode,running=p.returncode is None,output=text,truncated=size>42000)
class Link(sim.Handler):
    def log_message(self,*args):pass
    def do_GET(self):self.send_error(405)
    def do_POST(self):
        global last_contact
        if not self.allowed():return
        n=int(self.headers['Content-Length'])
        if self.path!='/codex' or not 0<n<4000000:return self.send_error(400)
        req=json.loads(self.rfile.read(n))
        last_contact=time.time()
        a=active;info=req['info']
        st=read(M/'status.json',{'state':'initializing','completed':[]})
        response=dict(status=st,ticket=a.ticket if a else None,results={k:read(E/k/'chain-result.json') for k in st.get('completed',[]) if k not in req['known']})
        if a and info.get('uid')==a.ticket['uid']:
            if not a.identity and info['identity']:
                v=info['identity'];ctx=v['context']
                assert ctx['model']=='gpt-6.2-sol' and ctx['effort']=='high'
                assert not a.ticket['resume'] or a.ticket['resume']==v['thread_id']
                dump(a.out/'lihe.json',info)
                a.pid=info['pid'];a.identity=v
                print(iso(),'verified',v['thread_id'],ctx['turn_id'],flush=True)
            a.returncode=info['rc']
            answers={}
            if time.time()<a.ticket['deadline']:
                for k,v in req['calls'].items():
                    try:ans=a.call(k,v)
                    except Exception as e:ans=dict(error=repr(e))
                    if ans is not None:answers[k]=ans
            response['answers']=answers
        self.json_reply(200,response)
def install():
    relay.Remote=Local
    relay.unpack=sync_output
    c.scope_probe=probe
    c.subprocess=SimpleNamespace(Popen=Turn)
    c.stop=lambda p:p.close()
    c.thread_from_log=lambda path:[active.identity['thread_id']] if active and active.identity else []
    c.gitless_identity=lambda thread,ws:active.identity['context']
def verify():
    if B==8:
        gate=read(M/'dispatch.json')
        A=R.parent/'franka_agent_trial/analysis/e8_accumulation_20261214'
        assert gate['budget_confirmed'] and gate['after']=='E7' and len(c.ORDER)==gate['chains']==32
        assert relay.digest(A/'PROTOCOL.json')==gate['protocol_sha256']
        assert relay.digest(A/'MANIFEST.json')==gate['manifest_sha256']
        manifest=read(A/'MANIFEST.json')
        changed=[k for k,v in manifest.items() if relay.digest(R/k)!=v]
        assert not changed,changed
        for f in (M/'harness').glob('*'):
            if f.is_file():assert relay.digest(f)==relay.digest(R/'lihe/e8'/f.name)
        print(iso(),'E8 verified',len(manifest),'files',flush=True)
    else:
        assert relay.digest(M/'harness/coordinator.py')=='2e6ecdc8e29b060d0a0539a811bc3b02d2e326177a739ff37c674a525acc3e94'
        assert read(E/'R1/chain-result.json')['chain']=='R1'
        print(iso(),'E7 verified',c.ORDER,flush=True)
def main():
    verify();install()
    if '--check' in sys.argv:return
    server=ThreadingHTTPServer((sim.HOST,sim.PORT+1),Link)
    server.token='Bearer '+(R/'lan.token').read_text().strip()
    threading.Thread(target=server.serve_forever,daemon=True).start()
    c.refresh('queued_after_E7' if B==8 else 'waiting_for_codex')
    if B==8:
        while read(R.parent/'oce-e7-20261214/migration/status.json',{}).get('state')!='complete':time.sleep(4)
    while time.time()-last_contact>2:time.sleep(.1)
    if B==7:
        assert (E/'C1/chain-result.json').is_file(), 'C1 handoff required'
        c.launch()
    else:c.run()
    time.sleep(8)
if __name__=='__main__':
    try:main()
    except Exception as e:
        if '--check' not in sys.argv:c.refresh('blocked',c.active,detail=repr(e))
        raise
