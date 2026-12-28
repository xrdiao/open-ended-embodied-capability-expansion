"""Qualification adapter consumes only public skeleton, mechanical kinematics and the state stream."""
from g1 import *
import onnxruntime as ort,mujoco as mj
from scipy.spatial.transform import Rotation as R
from collections import deque
z=np.load('sub3_largebox_003_mj_w_obj.npz')
pose=z['joint_pos']
xyz=pose[:,:3];rr=R.from_quat(pose[:,[4,5,6,3]])
qref=pose[:,7:]
vel=rr.inv().apply(np.gradient(xyz,.02,axis=0))
angles=rr.as_euler('xyz')
cmd=np.column_stack((vel[:,:2],xyz[:,2],angles[:,:2],np.gradient(angles[:,2],.02),qref))
kp=np.array([100,100,100,150,40,40]*2+[150]*3+[40,40,40,40,4,4,4]*2)
kd=np.array([2,2,2,4,2,2]*2+[4]*3+[5,5,5,5,.2,.2,.2]*2)
q0=np.array([-.2,0,0,.4,-.2,0]*2+[0]*3+[0,.4,0,1.2,0,0,0]+[0,-.4,0,1.2,0,0,0])
op=ort.SessionOptions();op.intra_op_num_threads=op.inter_op_num_threads=1
net=ort.InferenceSession('resources/YifWRobotics/G1-humanoid-TWIST2/assets/ckpts/twist2_1017_25k.onnx',op,providers=['CPUExecutionProvider'])
history=deque([np.zeros(127)]*10,maxlen=10);prev=np.zeros(29)
ready=np.r_[0,0,.782,0,0,0,q0]
ramp=.5-.5*np.cos(np.linspace(0,np.pi,51))
cmd=np.vstack([ready[None,:]*(1-ramp[:,None])+cmd[0,None,:]*ramp[:,None],cmd,cmd[-1,None,:]*(1-ramp[:,None])+ready[None,:]*ramp[:,None]])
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
