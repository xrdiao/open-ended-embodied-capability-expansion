from pathlib import Path
import json,hashlib,shutil,os
base=Path('/home/sysu/atest/oce-capability-update-20261213/platform')
ws0=base/'workspaces/g1/W1';task0=json.loads((base/'tasks/W1/task.json').read_text())
freeze=json.loads((base.parent/'frozen/W1/freeze.json').read_text())
expected_work={p.relative_to(ws0/'work').as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((ws0/'work').rglob('*')) if p.is_file()}
assert freeze.get('entry') or freeze.get('files')
poses={'SUPINE':'supine','PRONE':'prone','SIDE':'side'}
rows=[]
for label,pose in poses.items():
 tid='W1-CALIB-'+label
 dst=base/'workspaces/g1'/tid
 if dst.exists():shutil.rmtree(dst)
 def ignore(d,names):return {n for n in names if n in {'.bridge','evidence','.ros_connection.json','.sdk_connection.json','ros_env.sh'}}
 shutil.copytree(ws0,dst,symlinks=True,copy_function=os.link,ignore=ignore)
 shutil.rmtree(dst/'work');shutil.copytree(ws0/'work',dst/'work')
 (dst/'evidence').mkdir()
 (dst/'.bridge').mkdir()
 for n in ('.ros_connection.json','.sdk_connection.json','ros_env.sh'):
  p=dst/n
  if p.exists() or p.is_symlink():p.unlink()
 evaldir=base/'tasks'/tid;evaldir.mkdir(parents=True,exist_ok=True)
 ev={'observer':'standing_recovery','initial':pose}
 (evaldir/'evaluation.json').write_text(json.dumps(ev,indent=2)+'\n')
 meta=dict(task0);meta.update(task_id=tid,workspace=f'workspaces/g1/{tid}',evaluation=f'tasks/{tid}/evaluation.json',evaluation_sha256=hashlib.sha256((evaldir/'evaluation.json').read_bytes()).hexdigest(),budget={'formal_runs':1,'formal_seconds':50,'practice_runs':1,'practice_seconds':50,'practice_max_seconds':50})
 (evaldir/'task.json').write_text(json.dumps(meta,indent=2)+'\n')
 # Freeze exact code/model bytes before each replay.
 now={p.relative_to(dst/'work').as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((dst/'work').rglob('*')) if p.is_file()}
 assert now==expected_work,(tid,'candidate artifact changed during copy')
 rows.append({'task_id':tid,'pose':pose,'workspace':str(dst),'evaluation':str(evaldir/'evaluation.json'),'work_files':len(now),'work_manifest_sha256':hashlib.sha256(json.dumps(now,sort_keys=True).encode()).hexdigest()})
out=Path('/home/sysu/atest/franka_agent_trial/analysis/safety_calibration_20261214')
out.mkdir(parents=True,exist_ok=True)
(out/'HOST_REPLAY_PREPARATION.json').write_text(json.dumps({'source_task':'E5 W1','freeze_manifest_sha256':hashlib.sha256((base.parent/'frozen/W1/freeze.json').read_bytes()).hexdigest(),'candidate_work_manifest_sha256':hashlib.sha256(json.dumps(expected_work,sort_keys=True).encode()).hexdigest(),'replays':rows,'budget':'1 formal run per pose; 50 simulation seconds; zero practice; no solver sessions'},indent=2)+'\n')
print(json.dumps(rows,indent=2))
