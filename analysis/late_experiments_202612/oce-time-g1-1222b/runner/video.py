from device import *
def produce(task,folder,case):
 p=P('qa')/folder/case;out=P('reports')/(task+'-'+case+'.mp4')
 x=np.load(p/'trace.npz')['state'];m,d=make(task,case)
 m.vis.global_.offwidth=800;m.vis.global_.offheight=600
 m.vis.headlight.ambient[:]=.48
 cmd=['ffmpeg','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','800x600','-r','25','-i','-','-vcodec','libx264','-pix_fmt','yuv420p','-threads','2','-crf','19','-movflags','+faststart',str(out)]
 proc=sp.Popen(cmd,stdin=sp.PIPE)
 ref=np.load('public/reference.npz')
 def dot(pos,size,color):
  scene=r.scene;g=scene.geoms[scene.ngeom];scene.ngeom+=1
  mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_SPHERE,np.array([size]*3),np.array(pos),np.eye(3).flatten(),np.array(color,np.float32))
 with mj.Renderer(m,600,800) as r:
  for k in range(0,len(x)-1,20):
   d.qpos[:]=x[k,1:m.nq+1];mj.mj_forward(m,d)
   cam=mj.MjvCamera();mj.mjv_defaultCamera(cam);cam.type=mj.mjtCamera.mjCAMERA_FREE
   cam.lookat[:]=[.035,.07,.695] if task=='dance' else [.88,-.03,.625]
   cam.elevation=-10 if task=='dance' else -20;cam.azimuth=192 if task=='dance' else 122;cam.distance=2.17 if task=='dance' else 2.92
   r.update_scene(d,camera=cam)
   if task=='box':
    for phi in np.arange(64)*np.pi/32:dot([1.85+.15*np.cos(phi),.15*np.sin(phi),.005],.009,[.3,.94,.4,1.])
   else:
    for pos in ref['xyz'][min(k//10,500)]:dot(pos,.021,[.1,.85,1,.75])
   proc.stdin.write(r.render().tobytes())
 proc.stdin.close();assert proc.wait()==0
 print(out,out.stat().st_size)
produce('dance','D0','P1')
produce('box','B1','H2')
