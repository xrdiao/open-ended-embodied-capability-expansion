"""Single lihe Codex transport for the E7 and E8 sysu queues."""
import sys, os, json, uuid, time, re, subprocess, http.client, signal
from pathlib import Path
M=Path(__file__).resolve().parent
sys.path.insert(0,str(M.parent/'harness'))
import coordinator as c
from bridge_common import dump,read,iso
from lihe_relay import Remote
def post(data):
    conn=http.client.HTTPConnection(os.environ["OCE_SYSU_HOST"],port,timeout=6)
    try:
        conn.request('POST','/codex',body=json.dumps(data).encode(),headers={'Authorization':auth})
        resp=conn.getresponse()
        if resp.status!=200:raise RuntimeError(resp.status)
        return json.loads(resp.read())
    finally:conn.close()
def config(ws,d):
    # Expose only the stdio link. No command backend or local child agents.
    flags=[]
    for feature in ('shell_tool','unified_exec','shell_snapshot','multi_agent','multi_agent_v2'):
        flags+=['--disable',feature]
    profile=[x.replace('="write"','="read"') for x in c.profile(ws)]
    server='mcp_servers.oce={command="/usr/bin/python3",args=["-B","'+str(M/'stdio.py')+'","'+str(d)+'"],required=true,tool_timeout_sec=90,enabled_tools=["sysu_exec","sysu_poll"],default_tools_approval_mode="approve",tools={sysu_exec={approval_mode="approve"},sysu_poll={approval_mode="approve"}}}'
    return [c.CLI,'exec','--ignore-user-config','--ignore-rules',*profile,*flags,'-c',server,
        '-c','web_search="live"','-c','model_reasoning_effort="high"','-c','service_tier="default"',
        '--skip-git-repo-check','--json','--color','never','-m','gpt-6.2-sol']
def identity(thread,ws):
    for f in (Path.home()/'.codex/sessions').glob(f'*/*/*/*{thread}.jsonl'):
        for line in reversed(f.read_text(errors='replace').splitlines()):
            if '"turn_context"' not in line:continue
            try:r=json.loads(line)
            except ValueError:continue
            a=r.get('payload',{})
            if r.get('type')!='turn_context':continue
            from datetime import datetime
            if datetime.fromisoformat(r['timestamp']).timestamp()<info['started']-1:return None
            if a.get('cwd')==str(ws) and a.get('turn_id')!=ticket.get('previous_turn'):
                return {k:a.get(k) for k in ('cwd','model','effort','service_tier','turn_id','approval_policy','active_permission_profile')}
def start(t):
    global proc,d,ws,out,info,ticket
    uid=uuid.UUID(t['uid']).hex
    assert re.fullmatch(r'(solve|reuse)-[RC][123]|[ON][AB]',t['workspace'])
    ws=root/'sessions'/t['workspace']
    ws.mkdir(exist_ok=True)
    assert ws.resolve()==ws
    (ws/'AGENTS.md').write_text('本机只运行 Codex。仅使用 oce 的 sysu_exec 和 sysu_poll 处理当前任务的文件和命令，禁止本地执行。')
    out=root/'evidence'/t['code']/t['phase']/t['turn']
    out.mkdir(parents=True)
    d=out/'rpc';d.mkdir()
    ticket=t
    cmd=config(ws,d)
    if t['resume']:cmd+=['resume',str(uuid.UUID(t['resume']))]
    (out/'prompt.txt').write_text(t['prompt'])
    with (out/'events.jsonl').open('xb') as log,(out/'stderr.log').open('xb') as err,(out/'prompt.txt').open('rb') as inp:
        proc=subprocess.Popen([*cmd,'-'],cwd=ws,stdout=log,stderr=err,stdin=inp,start_new_session=True)
    info=dict(uid=uid,pid=proc.pid,started=time.time(),identity=None)
    dump(out/'start.json',dict(info,cmd=cmd,workspace=str(ws),deadline=t['deadline']))
    print(iso(),'Codex',t['code'],t['phase'],proc.pid,flush=True)
def stop():
    global proc,info
    if proc is not None:
        c.stop(proc)
        dump(out/'transport-end.json',dict(info,rc=proc.returncode,finished=time.time()))
    proc=None;info={}
def loop():
    global proc,info
    proc=None;info={};known=set();last=None
    try:
        while True:
            if proc and time.time()>=ticket['deadline']+1 and proc.poll() is None:c.stop(proc)
            calls={}
            if proc:
                if not info.get('identity'):
                    for thread in c.thread_from_log(out/'events.jsonl'):
                        context=identity(thread,ws)
                        if context:
                            info['identity']=dict(thread_id=thread,context=context,verified_at_epoch=time.time())
                            dump(out/'identity.json',info['identity'])
                            break
                info['rc']=proc.poll()
                if info['rc'] is not None and not next(d.glob('*.req'),None):
                    events=(out/'events.jsonl').read_text(errors='replace')
                    if 'MCP tool call requires approval' in events or 'Code Mode is unavailable' in events:
                        raise RuntimeError('MCP infrastructure unavailable. Keep the accepted thread and submission.')
                for f in d.glob('*.req'):
                    if not f.with_suffix('.res').exists():calls[f.stem]=read(f)
            try:
                data=post(dict(info=info,calls=calls,known=sorted(known)))
            except Exception as exc:
                print(iso(),type(exc).__name__,str(exc),flush=True);time.sleep(2);continue
            st=data['status']
            if st!=last:
                dump(root/'status.json',st);last=st
                print(iso(),st.get('state'),st.get('chain'),flush=True)
            for code,v in data.get('results',{}).items():
                assert re.fullmatch(r'[RC][123]|[ON][AB][1-8]',code)
                f=root/'evidence'/code/'chain-result.json'
                f.parent.mkdir(exist_ok=True)
                if not f.exists():dump(f,v)
                assert read(f)==v
                known.add(code)
            t=data.get('ticket')
            if proc and (not t or t['uid']!=info['uid']):stop()
            if t and not proc:
                assert re.fullmatch(r'[RC][123]|[ON][AB][1-8]',t['code']) and t['phase'] in ('solve','reuse') and re.fullmatch('turn-[0-9]+',t['turn'])
                start(t)
            if proc:
                for uid,v in data.get('answers',{}).items():
                    dump(d/(uuid.UUID(uid).hex+'.res'),v)
            if st['state']=='complete' and len(known)==len(st['completed']):return
            time.sleep(.18 if proc else .55)
    finally:stop()
if __name__=='__main__':
    for batch in [7,8]:
        root=M.parent.parent/f'oce-e{batch}-20261214'
        if read(root/'status.json',{}).get('state')=='complete':continue
        port=56800+batch*10-2
        auth='Bearer '+(root/'.relay-token').read_text().strip()
        loop()
