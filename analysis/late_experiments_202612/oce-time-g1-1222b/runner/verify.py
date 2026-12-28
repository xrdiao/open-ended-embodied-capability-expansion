import numpy as np,json,csv,base64,hashlib
import mujoco as mj
from device import *
from PIL import Image,ImageDraw
from pathlib import Path as P
out=P('reports');out.mkdir(exist_ok=True)
tab=[]
for task,folder in [('dance','D0'),('box','B1')]:
 for l in ['P1','P2','P3']+['H%d'%i for i in range(1,9)]:
  p=P('qa')/folder/l
  m,d=make(task,l);a=json.loads((p/'open.json').read_text());b=json.loads((p/'check.json').read_text())
  assert a['scene']==digest((CELL/(task+'.xml')).read_bytes()) and b['qualification']
  assert m.nu==29 and m.opt.timestep==.002 and not m.neq
  x=np.load(p/'trace.npz')['state'];worst=0
  for row in x[1:]:
   d.ctrl[:]=row[-29:];mj.mj_step(m,d)
   worst=max(worst,float(np.max(abs(d.qpos-row[1:1+m.nq]))))
  print(folder,l,b['qualification'],worst)
  assert worst<1e-9
  b['replay_max_error']=worst;b['archive']=str(p)
  tab.append(b)
  if l not in ('P1','H2','H1'):continue
  m.vis.global_.offwidth=720;m.vis.global_.offheight=540
  times=[.02,1.53,2.54,3.56,4.56,6.57,8.53,10.94] if task=='dance' else [.02,1.65,2.53,3.65,4.8,5.65,6.45,10.94]
  dest=out/(folder+'-'+l);dest.mkdir(exist_ok=True)
  with mj.Renderer(m,540,720) as r:
   for idx,t in enumerate(times):
    k=round(500*t);d.qpos[:]=x[k,1:m.nq+1];mj.mj_forward(m,d)
    cam=mj.MjvCamera();mj.mjv_defaultCamera(cam);cam.type=mj.mjtCamera.mjCAMERA_FREE
    cam.lookat[:]=[.035,.07,.695] if task=='dance' else [.88,-.03,.625]
    cam.elevation=-10 if task=='dance' else -20;cam.azimuth=193 if task=='dance' else 122
    cam.distance=2.32 if task=='dance' else 2.92
    r.update_scene(d,camera=cam)
    if task=='box':
     scene=r.scene
     for angle in np.arange(48)*np.pi/24:
      g=scene.geoms[scene.ngeom];scene.ngeom+=1
      mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_SPHERE,np.array([.009]*3),np.array([1.85+.15*np.cos(angle),.15*np.sin(angle),.005]),np.eye(3).flatten(),np.array([.2,.9,.5,1.],np.float32))
    frame=Image.fromarray(r.render());frame.save(dest/('%05d.png'%k))
  (dest/'seconds.json').write_text(json.dumps(times))
(out/'verified.json').write_text(json.dumps(tab,indent=2))
with open(out/'verified.csv','w') as f:
 wr=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for d in tab for k in d)));wr.writeheader();wr.writerows(tab)
def strip():
 pic=Image.new('RGB',(960,368),'#0c1821')
 for a,folder in enumerate(['D0-P1','B1-H2']):
  fs=sorted((out/folder).glob('*.png'))
  for col,idx in enumerate([1,3,5,7] if a==0 else [0,2,4,7]):
   im=Image.open(fs[idx]);pic.paste(im.resize((238,178)),(1+240*col,2+184*a))
 pic.save(out/'overview.jpg',quality=81);(out/'preview.txt').write_text(base64.b64encode((out/'overview.jpg').read_bytes()).decode())
strip()
