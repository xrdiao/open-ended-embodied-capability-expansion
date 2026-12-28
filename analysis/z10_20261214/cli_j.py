import sys,os,time,json,subprocess as sp,uuid,signal
from pathlib import Path
L=Path(__file__).resolve().parent
def stdio(d):
 tools=[]
 for n,t in [('shell','Run a shell command on the remote sysu computer (setup, internet, files, Python). Persistent /work. Max 150s.'),('robot','Like shell, with this machine connected to a freshly reset simulated robot during command, max 90s.'),('submit','Freeze /work with run.sh for independent evaluation. Only once. End after accepted.')]:
  tools.append(dict(name=n,description=t,inputSchema={'type':'object','properties':{} if n=='submit' else {'command':{'type':'string'}},'required':[] if n=='submit' else ['command'],'additionalProperties':False}))
 for line in sys.stdin:
  v=json.loads(line)
  if 'id' not in v:continue
  m=v['method'];p=v.get('params',{});a={'id':v['id'],'jsonrpc':'2.0'}
  if m=='initialize':a['result']=dict(protocolVersion=p['protocolVersion'],capabilities={'tools':{}},serverInfo=dict(name='ra-sysu',version='1'))
  elif m=='tools/list':a['result']={'tools':tools}
  elif m=='tools/call':
   u=uuid.uuid4().hex
   (d/(u+'.tmp')).write_text(json.dumps(p));(d/(u+'.tmp')).rename(d/(u+'.req'))
   while not (d/(u+'.res')).exists():time.sleep(.15)
   a['result']={'content':[{'type':'text','text':(d/(u+'.res')).read_text()}]}
  elif m=='ping':a['result']={}
  elif m in ['resources/list','resources/templates/list']:a['result']={'resources' if m=='resources/list' else 'resourceTemplates':[]}
  else:a['error']={'code':-32601,'message':'Unknown method'}
  print(json.dumps(a),flush=True)
def launch(tag):
 d=L/tag;d.mkdir();ws=L.parent/'oce-z10-x';ws.mkdir(exist_ok=True)
 sys.path.insert(0,str(L.parent/'oce-e7-20261214/harness'))
 from native_e3 import policy,CLI
 settings=[s.replace(', "/tmp"="write"','').replace('="write"','="read"') for s in policy(ws)]
 for f in ('shell_tool','unified_exec','shell_snapshot','multi_agent','multi_agent_v2'):settings+=['--disable',f]
 server='mcp_servers.ra={command="/usr/bin/python3",args=["-B","'+str(Path(__file__).resolve())+'","stdio","'+str(d)+'"],required=true,tool_timeout_sec=260,default_tools_approval_mode="approve",tools={shell={approval_mode="approve"},robot={approval_mode="approve"},submit={approval_mode="approve"}}}'
 cmd=[CLI,'exec','--ignore-user-config','--ignore-rules',*settings,'-c',server,'-c','web_search="live"','-c','model_reasoning_effort="high"','-c','service_tier="default"','--skip-git-repo-check','--json','--color','never','-m','gpt-6.2-sol','resume',json.loads((L/'x/native.jsonl').open().readline())['thread_id'],'-']
 prompt=(L/(tag+'.prompt')).read_text()
 (d/'argv').write_text(json.dumps(cmd));(d/'start').write_text(str(time.time()))
 with (d/'native.jsonl').open('w') as out,(d/'stderr').open('w') as err:
  p=sp.Popen(cmd,cwd=ws,stdin=sp.PIPE,stdout=out,stderr=err,start_new_session=True)
  try:p.communicate(prompt.encode(),timeout=1680)
  except sp.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait()
 (d/'end').write_text(json.dumps([time.time(),p.returncode]))
if sys.argv[1]=='stdio':stdio(Path(sys.argv[2]))
else:launch(sys.argv[1])
