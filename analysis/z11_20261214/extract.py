"""Native protocol audit. Read only the recorded solver threads, export tool invocations for research-side inspection."""
import json,hashlib,re
from pathlib import Path
root=Path(__file__).resolve().parent
def digest(data):return hashlib.sha256(data).hexdigest()
for t,row in json.loads((root/'dispatch.json').read_text()).items():
 th=row['native']['threadId']
 files=list((Path.home()/'.codex/sessions').glob('*/*/*/*'+th+'.jsonl'))
 if len(files)!=1:print(t,'source unavailable');continue
 raw=files[0].read_bytes()
 result=dict(thread=th,turn=row['native']['turnId'],sha256=digest(raw),contexts=[],calls=[],web=[],events=[])
 inspection=[]
 for line in raw.splitlines():
  e=json.loads(line);j=e['payload'];typ=j.get('type','')
  if e['type']=='turn_context':
   result['contexts'].append({k:j.get(k) for k in ('turn_id','model','effort','service_tier','cwd')})
  elif e['type']=='response_item' and typ in ('custom_tool_call','function_call'):
   body=j.get('input',j.get('arguments',''))
   info=dict(name=j.get('name'),time=e.get('timestamp'),sha256=digest(body.encode()),tools=sorted(set(re.findall(r'tools\.([a-zA-Z_0-9]+)',body))))
   result['calls'].append(info);inspection.append(dict(**info,body=body))
  elif e['type']=='response_item' and typ=='web_search_call':
   result['web'].append(j.get('action',{}))
  elif e['type']=='event_msg' and typ in ('task_started','task_complete','turn_aborted'):
   result['events'].append([typ,e.get('timestamp')])
 result['config_ok']=any(c['turn_id']==result['turn'] for c in result['contexts']) and all(c['model']=='gpt-6.2-sol' and c['effort']=='high' and c['service_tier'] in (None,'default') and c['cwd']==str(root/t) for c in result['contexts'])
 for name,data in [('native',result),('tools-private',inspection)]:
  (root/(t+'.'+name+'.json')).write_text(json.dumps(data,ensure_ascii=False,indent=1))
 print(t,result['config_ok'],len(result['calls']),len(result['web']),result['events'][-1:])

