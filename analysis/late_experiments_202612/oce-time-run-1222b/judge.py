from local_device import *
def score(p):
 import evaluate,device,numpy as np
 end=read(p/'close.json');h=read(p/'open.json');steps=end['steps']
 x=np.load(p/'trace.npz')['state'];m,d=device.make(h['task'],h['label'])
 err=0.
 for row in x[1:]:
  d.ctrl[:]=row[-29:]
  device.mj.mj_step(m,d)
  err=max(err,float(np.max(abs(d.qpos-row[1:m.nq+1]))))
 assert err<1e-9 and len(x)==steps+1
 valid=end['reason']=='complete' or (end['rc']==0 and end['reason'] in ('client_exit','BrokenPipeError(32, \'Broken pipe\')'))
 b=dict(success=False,normal_end=valid,replay_max_error=err,reason=end['reason'],rc=end['rc'],steps=steps)
 if steps<1:return b
 t=evaluate.check(p,quiet=True)
 b.update(t)
 if h['task']=='dance':
  task=steps>=5000 and t['end_standing'] and t['mpjpe_m']<=.12 and t['pelvis_rmse_m']<=.20 and t['support_match']>=.80
 else:
  task=t['highest_bottom_m']>=.10 and t['travel_m']>=1 and t['target_err_m']<=.15 and t['final_support'] and t['released']
 b.update(goal_met=bool(task),success=bool(task and valid and not end['warnings']),nonfoot_contact=bool(t['nonfoot_floor_s']))
 return b

