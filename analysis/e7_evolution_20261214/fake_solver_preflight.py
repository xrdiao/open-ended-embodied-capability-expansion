from pathlib import Path
import subprocess,shutil,json,hashlib,os,sys,time
src=Path('/home/sysu/atest/oce-capability-update-20261213/platform')
project=Path('/home/sysu/atest/franka_agent_trial')
root=project/'analysis/e7_evolution_20261214/preflight-platform'
if root.exists(): shutil.rmtree(root)
root.mkdir(parents=True)
for name in ('infrastructure',): shutil.copytree(src/name,root/name,symlinks=True)
(root/'robots').mkdir()
for name in ('g1','go2'): shutil.copytree(src/'robots'/name,root/'robots'/name,symlinks=True,copy_function=os.link)
(root/'.runtime').symlink_to(src/'.runtime',target_is_directory=True)
(root/'skills').symlink_to(project/'skills',target_is_directory=True)
(root/'artifact_store').mkdir()
shutil.copy2(src/'env.sh',root/'env.sh')
(root/'tasks').mkdir();(root/'workspaces').mkdir();(root/'runs').mkdir();(root/'private-evals').mkdir()
(root/'private-evals/PREFLIGHT.json').write_text(json.dumps({'observer':'standing_recovery','initial':'supine'})+'\n')
(root/'private-evals/PREFLIGHT-REUSE.json').write_text(json.dumps({'observer':'standing_recovery','initial':'supine'})+'\n')
py=src/'.runtime/bin/python'
def call(args,cwd=root,env=None,expect=(0,),timeout=90):
 p=subprocess.run(args,cwd=cwd,env=env,text=True,capture_output=True,timeout=timeout)
 if p.returncode not in expect: raise RuntimeError({'cmd':args,'code':p.returncode,'stdout':p.stdout[-3000:],'stderr':p.stderr[-3000:]})
 return {'returncode':p.returncode,'stdout':p.stdout[-1500:],'stderr':p.stderr[-1500:]}
def prepare(task):
 return call([str(py),'infrastructure/task.py','prepare','--robot','g1','--task-id',task,'--goal','Fake solver pipeline validation only; no task solving.','--evaluation',f'private-evals/{task}.json','--formal-runs','1','--formal-seconds','50','--practice-runs','3','--practice-seconds','15','--practice-max-seconds','5'])
prepare('PREFLIGHT');prepare('PREFLIGHT-REUSE')
ws=root/'workspaces/g1/PREFLIGHT';reuse=root/'workspaces/g1/PREFLIGHT-REUSE'
# This fake program only writes artifacts. It never imports SDK or publishes robot commands.
code="""import os,json,hashlib
from pathlib import Path
w=Path('work/preflight');w.mkdir(parents=True,exist_ok=True);phase=os.environ['PREFLIGHT_PHASE']
if phase=='attempt1':
 (w/'attempt-1.json').write_text(json.dumps({'partial':'stage-A','continued':False})+'\\n')
 raise SystemExit(75)
if phase=='resume':
 a=json.loads((w/'attempt-1.json').read_text());assert a['partial']=='stage-A'
 (w/'attempt-2.json').write_text(json.dumps({'partial':'stage-B','continued':True})+'\\n')
 (w/'controller.sh').write_text('#!/bin/sh\\nprintf frozen\\n')
 (w/'MERGED.json').write_text(json.dumps({'merged':['stage-A','stage-B'],'entry':'controller.sh'})+'\\n')
if phase=='reuse':
 m=json.loads((w/'MERGED.json').read_text());assert m['merged']==['stage-A','stage-B']
 assert (w/m['entry']).is_file()
 (w/'reuse-receipt.json').write_text(json.dumps({'reuse':'PASS','entry_sha256':hashlib.sha256((w/m['entry']).read_bytes()).hexdigest()})+'\\n')
"""
def run(ws,phase,expect):
 env=os.environ.copy();env['CONDA_PREFIX']='/home/sysu/miniforge3/envs/franka_ros';env['PATH']=env['CONDA_PREFIX']+'/bin:/usr/bin:/bin';env['PREFLIGHT_PHASE']=phase
 return call([str(ws/'run_task.sh'),'--practice','--seconds','5','--','python3','-c',code],cwd=ws,env=env,expect=expect,timeout=90)
r1=run(ws,'attempt1',(1,));r2=run(ws,'resume',(0,))
artifact=ws/'work/preflight'
manifest={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(artifact.iterdir()) if p.is_file()}
(reuse/'work/preflight').mkdir(parents=True)
for p in artifact.iterdir():
 if p.is_file(): shutil.copy2(p,reuse/'work/preflight'/p.name)
r3=run(reuse,'reuse',(0,))
receipt=json.loads((reuse/'work/preflight/reuse-receipt.json').read_text())
runs=list((ws/'evidence').glob('practice_*/program_result.json'))+list((reuse/'evidence').glob('practice_*/program_result.json'))
assert len(runs)==3,len(runs)
assert all(json.loads(p.read_text()).get('driver_stopped') for p in runs)
assert all((p.parent/'follow_receipt.json').is_file() for p in runs)
assert (artifact/'MERGED.json').is_file() and (reuse/'work/preflight/reuse-receipt.json').is_file()
out={'status':'PASS','formal_runs_consumed':0,'e7_practice_runs_consumed':0,'disposable_fake_practice_runs':3,'solver_program':'python -c fake file writer; no SDK import or robot commands','practice1_interrupted_after_persisting_stage_A':r1['returncode']==1,'practice2_resumed_and_merged_stage_A_B':True,'fresh_workspace_reuse_initialization':'PASS','driver_stop_receipts':len(runs),'program_result_receipts':len(runs),'frozen_artifact_sha256':manifest,'reuse_receipt':receipt,'workspace_paths':{'solve':str(ws),'reuse':str(reuse)},'note':'Three disposable 5-second practice runs only. No formal quota, E7 quota, real robot connection, or low-level motion command was used.'}
dest=project/'analysis/e7_evolution_20261214/FAKE_SOLVER_PREFLIGHT.json'
dest.write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(out,ensure_ascii=False,indent=2))
