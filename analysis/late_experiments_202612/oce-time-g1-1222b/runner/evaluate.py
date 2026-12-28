from device import *
from scipy.spatial.transform import Rotation as R
def check(base,quiet=False):
 p=P(base);h=json.loads((p/'open.json').read_text());end=json.loads((p/'close.json').read_text())
 m,d=make(h['task'],h['label']);x=np.load(p/'trace.npz');q=x['state'];c=x['contact'];n=len(q);f=m.geom('floor').id
 assert np.all(np.isfinite(q)) and np.all(np.isfinite(c)) and np.max(abs(q[:,0]-np.arange(n)*.002))<1e-7
 assert np.allclose(q[0,1:m.nq+1],d.qpos) and end['steps']==n-1
 g=c[:,1:3].astype(int);b=m.geom_bodyid[g];steps=c[:,0].astype(int)
 def pair(k,l):return ((k[:,0]&l[:,1])|(l[:,0]&k[:,1]))&(c[:,4]>.001)
 def timeline(mask):
  o=np.zeros(n,bool);o[steps[mask]]=True;return o
 feet=[m.body(k+'_ankle_roll_link').id for k in ['left','right']]
 bodynames=[m.body(i).name for i in range(m.nbody)]
 ground=g==f
 bad=pair(ground,~np.isin(b,[0]+feet+[i for i,nm in enumerate(bodynames) if nm=='box']))
 info=dict(case=h['label'],task=h['task'],completed=end['reason']=='complete',steps=n-1,warnings=end['warnings'],nonfoot_floor_s=timeline(bad).sum()*.002,lowest_pelvis=q[:,3].min(),depth_mm=max(0,-1000*c[:,3].min()) if len(c) else 0,peak_N=c[:,4].max() if len(c) else 0,terminal_z=q[-1,3])
 okay=info['completed'] and not info['warnings'] and not bad.any()
 if h['task']=='box':
  box=b==m.body('box').id
  arms=[np.isin(b,[i for i,k in enumerate(bodynames) if k.startswith(a) and ('wrist' in k or 'elbow' in k or 'shoulder' in k)]) for a in ('left','right')]
  hands=[timeline(pair(box,a)) for a in arms]
  robot=timeline(pair(box,(b!=0)&~box));on=timeline(pair(box,ground))
  pos=q[:,37:40];mat=R.from_quat(q[:,[41,42,43,40]]).as_matrix();bottom=pos[:,2]-np.abs(mat[:,2,:])@m.geom('box').size
  dual=hands[0]&hands[1]&(bottom>.01);air=np.flatnonzero(dual)
  travel=0 if len(air)==0 else np.linalg.norm(pos[air[-1],:2]-pos[air[0],:2])
  target=np.linalg.norm(pos[-1,:2]-[1.85,0]);released=not robot[-2]
  over=pair(box,(b!=0)&~box)
  info.update(travel_m=travel,highest_bottom_m=bottom.max(),target_err_m=target,last_touch_s=round(np.flatnonzero(robot)[-1]*.002,4) if robot.any() else None,final_support=bool(on[-2]),released=bool(released),dual_s=dual.sum()*.002,final_xyz=pos[-1].tolist(),tilt_deg=np.rad2deg(np.arccos(mat[-1,2,2].clip(-1,1))),box_robot_depth_mm=max(0.,-c[over,3].min(initial=0)*1e3),box_ground_min_mm=bottom.min()*1e3)
  okay=okay and bottom.max()>=.10 and travel>=1 and target<=.15 and released and on[-2]
  msg=np.round([bottom.max(),travel,target,bottom.min(),info['box_robot_depth_mm']],4)
 else:
  z=np.load('public/reference.npz');ids=[m.body(str(k)).id for k in z['body']];xyz=[]
  for row in q[:5001:10]:
   d.qpos[:]=row[1:37];mj.mj_kinematics(m,d);xyz.append(d.xpos[ids].copy())
  a=np.array(xyz);r=z['xyz'][:len(a)];idx=[1,3,4,6,7,9,10,12,13]
  diff=np.linalg.norm(a[:,idx]-r[:,idx],axis=-1)
  rmse=np.sqrt(np.mean(np.sum((a[:,0]-r[:,0])**2,axis=1)))
  sole=np.stack([timeline(pair(ground,b==u))[:5001:10] for u in feet],axis=-1)
  ideal=r[:,[4,10],2]<.055
  phase=(sole==ideal).mean()
  lifts=[(a[:,i,2].max()-.035) for i in [4,10]]
  single=[float((~sole[:,i]&sole[:,1-i]).sum()*.02) for i in [0,1]]
  hold=(q[-501:,3].min()>.6 and all(timeline(pair(ground,b==i))[-2] for i in feet))
  info.update(mpjpe_m=diff.mean(),pelvis_rmse_m=rmse,support_match=phase,actual_single_s=single,foot_lift=lifts,end_standing=bool(hold),static_mpjpe_m=np.linalg.norm(a[0,idx]-r[:,idx],axis=-1).mean())
  okay=okay and hold and phase>=.80 and diff.mean()<=.12 and rmse<=.20
  msg=np.round([diff.mean(),phase,rmse,*single,*lifts],4)
 info['qualification']=bool(okay)
 (p/'check.json').write_text(json.dumps(info,default=lambda v:v.item(),indent=2))
 if not quiet:print(str(base),bool(okay),msg,info['nonfoot_floor_s'])
 return info
if __name__=='__main__':
 for name in sys.argv[1:]:check(name)
