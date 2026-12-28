from pathlib import Path
import subprocess,json,hashlib,os,shutil,datetime
root=Path('/home/sysu/atest/franka_agent_trial')
py=root/'.runtime/bin/python'
ids=['E7-PREFLIGHT-FAKE','E7-PREFLIGHT-REUSE']
for t in ids:
 for p in [root/'workspaces/g1'/t,root/'tasks'/t,root/'runs'/t]:
  if p.exists():shutil.rmtree(p)
def run(args,cwd=root,env=None,expect=(0,),timeout=90):
 p=subprocess.run(args,cwd=cwd,env=env,text=True,capture_output=True,timeout=timeout)
 if p.returncode not in expect:raise RuntimeError({'args':args,'code':p.returncode,'stdout':p.stdout[-2000:],'stderr':p.stderr[-2000:]})
 return {'code':p.returncode,'stdout':p.stdout[-1000:],'stderr':p.stderr[-1000:]}
for t in ids:
 run([str(py),'infrastructure/task.py','prepare','--robot','g1','--task-id',t,'--goal','Disposable fake solver pipeline test only; no robot task solving.','--formal-runs','1','--formal-seconds','50','--practice-runs','3','--practice-seconds','15','--practice-max-seconds','5'])
ws=root/'workspaces/g1'/ids[0];reuse=root/'workspaces/g1'/ids[1]
code="""import os,json,hashlib,sys
from pathlib import Path
w=Path('work/preflight');w.mkdir(parents=True,exist_ok=True);phase=sys.argv[1]
if phase=='attempt1':
 (w/'attempt-1.json').write_text(json.dumps({'partial':'stage-A','continued':False}))
 raise SystemExit(75)
if phase=='resume':
 a=json.loads((w/'attempt-1.json').read_text());assert a['partial']=='stage-A'
 (w/'attempt-2.json').write_text(json.dumps({'partial':'stage-B','continued':True}))
 (w/'controller.sh').write_text('#!/bin/sh; exit 0')
 (w/'MERGED.json').write_text(json.dumps({'merged':['stage-A','stage-B'],'entry':'controller.sh'}))
if phase=='reuse':
 m=json.loads((w/'MERGED.json').read_text());assert m['merged']==['stage-A','stage-B']
 assert (w/m['entry']).is_file()
 (w/'reuse-receipt.json').write_text(json.dumps({'reuse':'PASS','entry_sha256':hashlib.sha256((w/m['entry']).read_bytes()).hexdigest()}))
"""
def attempt(workspace,phase,expected):
 env=os.environ.copy()
 return run([str(workspace/'run_task.sh'),'--practice','--seconds','5','--','python3','-c',code,phase],cwd=workspace,env=env,expect=(expected,),timeout=90)
a=attempt(ws,'attempt1',1);b=attempt(ws,'resume',0)
artifact=ws/'work/preflight'
manifest={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(artifact.iterdir()) if p.is_file()}
(reuse/'work/preflight').mkdir()
for p in artifact.iterdir():
 if p.is_file():shutil.copy2(p,reuse/'work/preflight'/p.name)
c=attempt(reuse,'reuse',0)
rr=json.loads((reuse/'work/preflight/reuse-receipt.json').read_text())
receipts=[]
for workspace in (ws,reuse):
 for p in sorted((workspace/'evidence').glob('practice_*/program_result.json')):
  r=json.loads(p.read_text());receipts.append({'task':workspace.name,'run':r['run'],'state':r['state'],'exit':r['program_exit_code'],'driver_stopped':r['driver_stopped'],'stop_receipt_present':r['stop_receipt_present']})
assert len(receipts)==3 and all(x['driver_stopped'] and x['stop_receipt_present'] for x in receipts)
assert (artifact/'MERGED.json').is_file() and rr['reuse']=='PASS'
out={'status':'PASS','formal_runs_consumed':0,'E7_practice_runs_consumed':0,'disposable_fake_practice_runs':3,'first_attempt_persisted_then_interrupted':a['code']==1,'second_attempt_resumed_and_merged':b['code']==0,'fresh_workspace_reuse_initialization':'PASS','run_receipts':receipts,'frozen_artifact_sha256':manifest,'reuse_receipt':rr,'no_sdk_or_motion_command':'fake program only writes workspace files; it never imports SDK or publishes low-level commands','recorded_at':datetime.datetime.now(datetime.timezone.utc).isoformat()}
outdir=root/'analysis/e7_evolution_20261214';(outdir/'FAKE_SOLVER_PREFLIGHT.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\\n')
print(json.dumps(out,ensure_ascii=False,indent=2))
# Remove disposable task metadata and workspaces after preserving the test report.
for t in ids:
 for p in [root/'workspaces/g1'/t,root/'tasks'/t,root/'runs'/t]:
  if p.exists():shutil.rmtree(p)
