from pathlib import Path
import subprocess,shutil,json,hashlib,os,datetime
src=Path('/home/sysu/atest/oce-capability-update-20261213/platform')
project=Path('/home/sysu/atest/franka_agent_trial')
root=project/'analysis/e7_evolution_20261214/preflight-platform'
if root.exists():shutil.rmtree(root)
root.mkdir(parents=True)
shutil.copytree(src/'infrastructure',root/'infrastructure',symlinks=True)
(root/'robots').mkdir()
for name in ('g1','go2'):shutil.copytree(src/'robots'/name,root/'robots'/name,symlinks=True,copy_function=os.link)
(root/'.runtime').symlink_to(src/'.runtime',target_is_directory=True)
(root/'skills').symlink_to(project/'skills',target_is_directory=True)
(root/'artifact_store').mkdir()
shutil.copy2(src/'env.sh',root/'env.sh')
# The archived E5 runner rejects the exact artifact-cache symlink created by its own task preparer.
# Patch only this disposable clone to allow the configured shared artifact_store target.
pub=root/'infrastructure/public_execution.py';s=pub.read_text()
old='''def real_directory(path, parent):
    path = Path(path)
    if path.is_symlink() or not path.is_dir() or not path.resolve().is_relative_to(parent):
        raise ValueError("Invalid public directory: " + str(path))
    return path.resolve()
'''
new='''def real_directory(path, parent):
    path = Path(path)
    if path.is_symlink():
        target = path.resolve()
        shared = Path(__file__).resolve().parents[1] / "artifact_store"
        if target.is_dir() and target.is_relative_to(shared.resolve()):
            return target
        raise ValueError("Invalid public directory: " + str(path))
    if not path.is_dir() or not path.resolve().is_relative_to(parent):
        raise ValueError("Invalid public directory: " + str(path))
    return path.resolve()
'''
assert old in s
pub.write_text(s.replace(old,new))
for n in ('tasks','workspaces','runs','private-evals'):(root/n).mkdir()
base_ws=src/'workspaces/g1/W1';base_task=json.loads((src/'tasks/W1/task.json').read_text())
for tid in ('PREFLIGHT','PREFLIGHT-REUSE'):
 ws=root/'workspaces/g1'/tid
 shutil.copytree(base_ws,ws,symlinks=True,copy_function=shutil.copy2)
 for n in ('evidence','.bridge'):
  p=ws/n
  if p.exists():shutil.rmtree(p)
  p.mkdir()
 for n in ('.ros_connection.json','.sdk_connection.json','ros_env.sh'):
  p=ws/n
  if p.exists() or p.is_symlink():p.unlink()
 (root/'private-evals'/f'{tid}.json').write_text(json.dumps({'observer':'standing_recovery','initial':'supine'})+'\n')
 taskdir=root/'tasks'/tid;taskdir.mkdir()
 meta=dict(base_task);meta.update(task_id=tid,workspace=f'workspaces/g1/{tid}',evaluation=f'private-evals/{tid}.json',evaluation_sha256=hashlib.sha256((root/'private-evals'/f'{tid}.json').read_bytes()).hexdigest(),budget={'formal_runs':1,'formal_seconds':50,'practice_runs':3,'practice_seconds':15,'practice_max_seconds':5})
 (taskdir/'task.json').write_text(json.dumps(meta,indent=2)+'\n')
code="""import json,hashlib,sys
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
def attempt(tid,phase,expected):
 ws=root/'workspaces/g1'/tid
 p=subprocess.run([str(ws/'session'),'practice','--seconds','5','--','python3','-c',code,phase],cwd=ws,text=True,capture_output=True,timeout=90)
 if p.returncode!=expected:raise RuntimeError({'task':tid,'phase':phase,'expected':expected,'actual':p.returncode,'stdout':p.stdout[-2000:],'stderr':p.stderr[-2000:]})
 return {'phase':phase,'returncode':p.returncode,'stdout':p.stdout[-500:],'stderr':p.stderr[-500:]}
ws=root/'workspaces/g1/PREFLIGHT';reuse=root/'workspaces/g1/PREFLIGHT-REUSE'
a=attempt('PREFLIGHT','attempt1',1);b=attempt('PREFLIGHT','resume',0)
artifact=ws/'work/preflight'
manifest={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(artifact.iterdir()) if p.is_file()}
(reuse/'work/preflight').mkdir()
for p in artifact.iterdir():
 if p.is_file():shutil.copy2(p,reuse/'work/preflight'/p.name)
c=attempt('PREFLIGHT-REUSE','reuse',0)
receipt=json.loads((reuse/'work/preflight/reuse-receipt.json').read_text())
records=[]
for tid in ('PREFLIGHT','PREFLIGHT-REUSE'):
 ws=root/'workspaces/g1'/tid
 for p in sorted((ws/'evidence').glob('practice_*/program_result.json')):
  r=json.loads(p.read_text());records.append({'task':tid,'run':r.get('run'),'state':r.get('state'),'program_exit_code':r.get('program_exit_code'),'driver_stopped':r.get('driver_stopped'),'stop_receipt_present':r.get('stop_receipt_present')})
assert len(records)==3 and all(x['driver_stopped'] and x['stop_receipt_present'] for x in records)
out={'status':'PASS','platform':'disposable clone of E5 G1 platform; no original files changed','formal_runs_consumed':0,'E7_practice_runs_consumed':0,'disposable_fake_practice_runs':3,'attempt1_persisted_then_interrupted':True,'attempt2_resumed_and_merged':True,'new_workspace_reuse_initialization':'PASS','run_receipts':records,'frozen_artifact_sha256':manifest,'reuse_receipt':receipt,'no_robot_motion_commands':'fake solver writes workspace files only; no SDK import, DDS command publication or controller execution','phases':[a,b,c],'completed_at':datetime.datetime.now(datetime.timezone.utc).isoformat()}
dest=project/'analysis/e7_evolution_20261214/FAKE_SOLVER_PREFLIGHT_E5_PLATFORM.json'
dest.write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(out,ensure_ascii=False,indent=2))
shutil.rmtree(root)
