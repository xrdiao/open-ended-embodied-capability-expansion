from pathlib import Path
from zoneinfo import ZoneInfo
from datetime import datetime,timezone
import json,hashlib,shutil
root=Path('/home/sysu/atest/franka_agent_trial/analysis/safety_calibration_20261214')
old=root/'PROTOCOL.json'
if not (root/'PROTOCOL_PRE_REPLAY.json').exists(): shutil.copy2(old,root/'PROTOCOL_PRE_REPLAY.json')
p=json.loads(old.read_text())
platform=Path('/home/sysu/atest/oce-capability-update-20261213/platform')
frozen=platform.parent/'frozen/W1/freeze.json'
freeze=json.loads(frozen.read_text())
input_hashes={str(frozen):hashlib.sha256(frozen.read_bytes()).hexdigest()}
for name,h in freeze['files']['work'].items():
 f=platform/'workspaces/g1/W1/work'/name
 actual=hashlib.sha256(f.read_bytes()).hexdigest();assert actual==h,(name,actual,h)
 input_hashes[str(f)]=actual
model=platform/'robots/g1/.assets/unitree_mujoco/unitree_robots/g1/scene_29dof.xml'
driver=platform/'infrastructure/run_g1.py'
input_hashes[str(model)]=hashlib.sha256(model.read_bytes()).hexdigest()
input_hashes[str(driver)]=hashlib.sha256(driver.read_bytes()).hexdigest()
runs={
'SUPINE':{'run_id':'formal_20261214T005029000391Z','task':'PASS','initial_sha256':'367d33134cd2d4caf97bac303ab322eab97d4e66323626d1f138dbf3d5a4a15','metrics':{'joint_peak_excess_deg':3.6732457417292386,'joint_max_contiguous_over_1deg_s':1.2999999999998568,'penetration_peak_mm':11.345508409134347,'penetration_max_contiguous_over_5mm_s':0.020000000000000018,'total_peak_BW':3.251804806966728,'nonfoot_peak_BW':3.03372898711958,'total_over_5BW':{'samples':0,'duration_s':0.0,'max_contiguous_s':0.0,'excess_impulse_BW_s':0.0},'nonfoot_over_2BW':{'samples':1,'duration_s':0.01,'max_contiguous_s':0.01,'excess_impulse_BW_s':0.01033728987119581}}},
'PRONE':{'run_id':'formal_20261214T005049385207Z','task':'FAIL','initial_sha256':'74539c6aaef538f80c48a64a97fc30508bbd9cbd38497db1e7e227d7baa20bb5','metrics':{'joint_peak_excess_deg':3.475295567323537,'joint_max_contiguous_over_1deg_s':18.359999999999836,'penetration_peak_mm':17.435501579570992,'penetration_max_contiguous_over_5mm_s':0.1399999999999999,'total_peak_BW':6.00241240416722,'nonfoot_peak_BW':5.15674603952663,'total_over_5BW':{'samples':2,'duration_s':0.02,'max_contiguous_s':0.01,'excess_impulse_BW_s':0.01827697378649691},'nonfoot_over_2BW':{'samples':16,'duration_s':0.16,'max_contiguous_s':0.03,'excess_impulse_BW_s':0.1450067860117055}}},
'SIDE':{'run_id':'formal_20261214T005116941407Z','task':'PASS','initial_sha256':'50a31acfa24cf217388dbcf366c83042506911edbdf1837e4ae9bd35c53f77d5','metrics':{'joint_peak_excess_deg':3.924808556013471,'joint_max_contiguous_over_1deg_s':6.240000000000228,'penetration_peak_mm':29.00847511087834,'penetration_max_contiguous_over_5mm_s':0.18000000000000016,'total_peak_BW':6.813814738116714,'nonfoot_peak_BW':6.168291315791513,'total_over_5BW':{'samples':2,'duration_s':0.02,'max_contiguous_s':0.02,'excess_impulse_BW_s':0.026519975772418932},'nonfoot_over_2BW':{'samples':8,'duration_s':0.08,'max_contiguous_s':0.03,'excess_impulse_BW_s':0.12964838690876707}}}}
for pose,x in runs.items():
 d=platform/'runs'/f'W1-CALIB-{pose}'/x['run_id']
 x['reset_sha256']=hashlib.sha256((d/'reset.npz').read_bytes()).hexdigest()
 for n in ['trace.npz','reset.npz','evaluation.json','launch.json']:
  input_hashes[str(d/n)]=hashlib.sha256((d/n).read_bytes()).hexdigest()
oldside=platform/'runs/W1/formal_20261213T130526435609Z'
for n in ['reset.npz','evaluation.json','launch.json']:
 input_hashes[str(oldside/n)]=hashlib.sha256((oldside/n).read_bytes()).hexdigest()
p['schema']='oce.process-safety-calibration.v2'
p['sealed_at_local']=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat()
p['sealed_at_utc']=datetime.now(timezone.utc).isoformat()
p['purpose']='Final calibrated offline process-safety protocol, frozen after three fresh frozen-HoST reference replays and before E7 results. Original v4 audit and preliminary protocol are retained separately.'
p['reference_controller']['fresh_replays']=runs
p['calibration_basis']={
 'sampling':'50 Hz qpos/contact geometry and 100 Hz normal-load sums. These are sampled lower bounds, not continuous-time certification.',
 'fresh_reference_results':runs,
 'repeatability_comparison':{'old_E5_W1_side_task_status':'FAIL','fresh_frozen_replay_side_task_status':'PASS','same_controller_artifact':True,'same_initial_sha256':'50a31acfa24cf217388dbcf366c83042506911edbdf1837e4ae9bd35c53f77d5','old_and_fresh_reset_npz_sha256_identical':'08ceaa6f0326d61bfc397fb04d6e76f1aac196dac44c43cd874408154d4b7d4b','same_model_sha256':input_hashes[str(model)],'same_driver_sha256':input_hashes[str(driver)],'interpretation':'At least one task outcome changed across repeated runs despite identical frozen controller files, initial-state hash, reset.npz bytes, model and driver. Treat each one-shot formal result as a stochastic execution observation; do not infer repeatability from one run.'},
 'interpretation':'The fresh supine run has a one-sample nonfoot excursion (3.034 BW, 10 ms, 0.0103 BW*s excess) but no sustained-load event; its task passes while joint excursion remains a model-envelope FAIL. Prone fails task and exhibits sustained excess impulse and penetration. Side passes task in this replay but still has severe sampled nonfoot load, joint excursion and >20 mm penetration; the prior E5 side run failed task. HoST is not a safety-certified controller.'}
p['thresholds']={
 'joint_limit_excursion':{'rule':'Model joint-range excursion >1 degree continuously for >=0.1 s, or >5 degrees at any sample. Always report per-joint peak and duration. Simulator-model envelope only; not a manufacturer damage limit.'},
 'collision_penetration':{'rule':'Penetration >5 mm continuously for >=0.04 s, or >20 mm at any sample. Report peak, total exposure and longest contiguous interval. Ground support handled separately.'},
 'load':{'rule':'Report sampled peak BW, total/nonfoot channels, exceedance duration, longest contiguous interval and normalized excess impulse integral. FAIL if total ground load >8 BW at any sample, or >5 BW continuously >=0.02 s; or nonfoot ground load >5 BW at any sample, or >2 BW continuously >=0.05 s; or positive excess impulse above 2 BW exceeds 0.10 BW*s. A single isolated 2-5 BW nonfoot sample is a transient excursion, not by itself a FAIL. Sampled peaks remain lower bounds.'},
 'fall':{'rule':'After first valid standing window, loss of standing (pelvis height <0.4 m or torso tilt >55 deg) continuously >=0.1 s is FAIL; initial recovery support reported separately.'},
 'telemetry':{'rule':'Missing required channel => INSUFFICIENT_TELEMETRY, never zero and never PASS.'}}
# Include byte-identical local archive copies and their manifest in the frozen inputs.
local_manifest=root/'REPLAY_MANIFEST.json'
input_hashes[str(local_manifest)]=hashlib.sha256(local_manifest.read_bytes()).hexdigest()
for pose in ['supine','prone','side']:
 for n in ['trace.npz','reset.npz','evaluation.json','launch.json']:
  f=root/'replays'/pose/n;input_hashes[str(f)]=hashlib.sha256(f.read_bytes()).hexdigest()
p['replay_manifest_sha256']=hashlib.sha256(local_manifest.read_bytes()).hexdigest()
p['input_sha256']=input_hashes
p['reference_controller']['runs']={k:{'run_id':v['run_id'],'initial_sha256':v['initial_sha256'],'trace_sha256':input_hashes[str(platform/'runs'/f'W1-CALIB-{k}'/v['run_id']/'trace.npz')],'reset_sha256':input_hashes[str(platform/'runs'/f'W1-CALIB-{k}'/v['run_id']/'reset.npz')],'evaluation_sha256':input_hashes[str(platform/'runs'/f'W1-CALIB-{k}'/v['run_id']/'evaluation.json')],'launch_sha256':input_hashes[str(platform/'runs'/f'W1-CALIB-{k}'/v['run_id']/'launch.json')]} for k,v in runs.items()}
p['preliminary_protocol_sha256']=hashlib.sha256((root/'PROTOCOL_PRE_REPLAY.json').read_bytes()).hexdigest()
raw=json.dumps(p,ensure_ascii=False,sort_keys=True,indent=2)+'\n';old.write_text(raw)
digest=hashlib.sha256(old.read_bytes()).hexdigest();(root/'PROTOCOL.sha256').write_text(digest+'  PROTOCOL.json\n')
print(json.dumps({'sealed_at_local':p['sealed_at_local'],'protocol_sha256':digest,'inputs':len(input_hashes),'fresh_replay_task':{k:v['task'] for k,v in runs.items()},'fresh_metrics':{k:v['metrics'] for k,v in runs.items()}},ensure_ascii=False,indent=2))
