"""Codex stdio tools. No local executor or shell fallback."""
from pathlib import Path
import json, time, sys, uuid
D=Path(sys.argv[1])
tools=[
 dict(name='sysu_exec',description='Run a shell command in the current isolated public workspace on sysu. All edits, scripts, downloads and ./session calls run there. Long commands return a job ID. Do not retry, use sysu_poll.',inputSchema={'type':'object','properties':{'command':{'type':'string'},'wait_s':{'type':'number'}},'required':['command'],'additionalProperties':False}),
 dict(name='sysu_poll',description='Read a running or finished job on sysu. The ID is from sysu_exec.',inputSchema={'type':'object','properties':{'job':{'type':'string'},'wait_s':{'type':'number'}},'required':['job'],'additionalProperties':False})]
for line in sys.stdin:
    v=json.loads(line)
    if 'id' not in v:continue
    m=v['method'];p=v.get('params',{})
    ans={'jsonrpc':'2.0','id':v['id']}
    if m=='initialize':
        ans['result']={'protocolVersion':p['protocolVersion'],'capabilities':{'tools':{}},'serverInfo':{'name':'oce-sysu','version':'1.0'}}
    elif m=='tools/list':ans['result']={'tools':tools}
    elif m=='tools/call' and p['name'] in ('sysu_exec','sysu_poll'):
        uid=uuid.uuid4().hex
        (D/(uid+'.tmp')).write_text(json.dumps(p))
        (D/(uid+'.tmp')).replace(D/(uid+'.req'))
        ret=D/(uid+'.res')
        while not ret.is_file():time.sleep(.08)
        ans['result']={'content':[{'type':'text','text':ret.read_text()}]}
    elif m in ['resources/list','resources/templates/list']:
        ans['result']={'resources' if m=='resources/list' else 'resourceTemplates':[]}
    elif m=='ping':ans['result']={}
    else:ans['error']={'code':-32601,'message':'Unknown method'}
    print(json.dumps(ans),flush=True)
