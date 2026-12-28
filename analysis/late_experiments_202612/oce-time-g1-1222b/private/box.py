import sys,os
from g1 import *
base='resources/Cybercal/HOIC-baseline'
sys.path.insert(0,base)
import onnxruntime as ort
# Single thread to avoid CPU contention.
orig=ort.InferenceSession
def create(p):
 opts=ort.SessionOptions();opts.intra_op_num_threads=opts.inter_op_num_threads=1
 return orig(p,opts,providers=['CPUExecutionProvider'])
ort.InferenceSession=create
from utils.intermimic import InterMimicRod
u=InterMimicRod(base+'/controller/policy/haic/box_plane/policy-hbrlhotq-final.onnx',base+'/controller/motion/mirobotA/box_1')
u.reset_history()
print('frames',u.refmotion.motion_steps,file=sys.stderr)
for i,s in enumerate(states()):
 q=s[8:37];dq=s[43:72]
 if i%10==0:
  if u.refmotion.t>=u.refmotion.motion_steps-1:u.refmotion.t=u.refmotion.motion_steps-2
  state={'qj':q.astype('f'),'quat':s[[73,74,75,72]].astype('f'),'ang_vel':s[76:79].astype('f')}
  res=u.step(state)
  if i%250==0:print(i,float(np.linalg.norm(u.action)),file=sys.stderr)
 tau=(res.target_dof_pos-q)*res.dof_kps-dq*res.dof_kds
 send(np.clip(tau,-u.torque_limits,u.torque_limits))
