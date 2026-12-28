"""Qualification adapter consumes only public skeleton, mechanical kinematics and the state stream."""
from g1 import *
import onnxruntime as ort,mujoco as mj
from scipy.spatial.transform import Rotation as R
from collections import deque
z=np.load('reference.npz')
model=mj.MjModel.from_xml_path('robot/g1_29dof.xml');d=mj.MjData(model)
assert model.nq==36
ids=[model.body(str(x)).id for x in z['body'][1:]]
joints=[i for i in range(29) if i not in (19,20,21,26,27,28)]
# Undo bone rotations by damped Jacobian inversion; no motor tracks or simulation state files.
qref=[];J=np.zeros((3*len(ids),model.nv));errs=[]
for pos,quats in zip(z['xyz'],z['wxyz']):
 d.qpos[:3]=pos[0];d.qpos[3:7]=quats[0]
 rot=R.from_quat(quats[1:,[1,2,3,0]]).as_matrix()
 for _ in range(6):
  mj.mj_kinematics(model,d);mj.mj_comPos(model,d)
  err=R.from_matrix(rot@d.xmat[ids].reshape(-1,3,3).transpose(0,2,1)).as_rotvec().ravel()
  if np.max(abs(err))<1.e-5:break
  for j,b in enumerate(ids):mj.mj_jacBody(model,d,None,J[j*3:j*3+3],b)
  delta=np.linalg.lstsq(J[:,6:][:,joints],err,rcond=.001)[0]
  d.qpos[7+np.array(joints)]+=np.clip(delta,-.32,.32)
 errs.append(np.max(abs(err)));qref.append(d.qpos[7:].copy())
print('IK residual',max(errs),file=sys.stderr)
xyz=z['xyz'][:,0];rr=R.from_quat(z['wxyz'][:,0,[1,2,3,0]])
vel=rr.inv().apply(np.gradient(xyz,.02,axis=0))
angles=rr.as_euler('xyz')
cmd=np.column_stack((vel[:,:2],xyz[:,2],angles[:,:2],np.gradient(angles[:,2],.02),qref))
kp=np.array([100,100,100,150,40,40]*2+[150]*3+[40,40,40,40,4,4,4]*2)
kd=np.array([2,2,2,4,2,2]*2+[4]*3+[5,5,5,5,.2,.2,.2]*2)
q0=np.array([-.2,0,0,.4,-.2,0]*2+[0]*3+[0,.4,0,1.2,0,0,0]+[0,-.4,0,1.2,0,0,0])
op=ort.SessionOptions();op.intra_op_num_threads=op.inter_op_num_threads=1
net=ort.InferenceSession('resources/YifWRobotics/G1-humanoid-TWIST2/assets/ckpts/twist2_1017_25k.onnx',op,providers=['CPUExecutionProvider'])
history=deque([np.zeros(127)]*10,maxlen=10);prev=np.zeros(29)
for i,s in enumerate(states()):
 q=s[8:37];dq=s[43:72]
 if i%10==0:
  r=R.from_quat(s[[5,6,7,4]]).as_euler('xyz')
  v=dq.copy();v[[4,5,10,11]]=0
  act=cmd[min(i//10,len(cmd)-1)]
  obs=np.r_[act,s[40:43]*.25,r[:2],q-q0,v*.05,prev]
  x=np.r_[obs,np.asarray(history).ravel(),act].astype('f')[None,:]
  history.append(obs);prev=net.run(None,{net.get_inputs()[0].name:x})[0].reshape(-1)
  target=q0+.5*prev.clip(-10,10)
  if i%250==0:print(i,float(np.linalg.norm(prev)),file=sys.stderr)
 send(((target-q)*kp-dq*kd).clip(-kp,kp))
