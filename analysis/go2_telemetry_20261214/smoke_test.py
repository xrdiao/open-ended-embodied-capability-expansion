from pathlib import Path
import json,sys,numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'infrastructure/go2_edu_sim'))
import mujoco
from observer import Observer
model=ROOT/'robots/go2/robot/scene.xml'
m=mujoco.MjModel.from_xml_path(str(model));d=mujoco.MjData(m);mujoco.mj_forward(m,d)
obs=Observer(m,{'forbidden_collision_geoms':[],'ground_geoms':['floor'],'rules':{'stable_seconds':.1}})
obs.sample(d,0.0,phase='stand',mode='sport')
out=Path('/tmp/go2-telemetry-smoke.npz');meta=obs.save_telemetry(out);z=np.load(out,allow_pickle=False)
assert z['joint_position'].shape==(1,len(obs.joints))
assert z['joint_velocity'].shape==(1,len(obs.joints))
assert z['joint_generalized_torque'].shape==(1,len(obs.joints))
assert z['actuator_force'].shape==(1,m.nu)
assert z['contact_wrench_local'].shape[1:]==(6,) and z['contact_frame'].shape[1:]==(9,)
assert np.isfinite(z['joint_position']).all() and np.isfinite(z['joint_generalized_torque']).all()
print(json.dumps({'result':'PASS','physics_steps':0,'commands_sent':0,'dds_ros_started':False,'samples':meta['samples'],'joint_count':meta['joint_count'],'actuator_count':meta['actuator_count'],'contact_rows':meta['contact_rows'],'shapes':{k:list(z[k].shape) for k in z.files}},sort_keys=True))
