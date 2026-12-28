from pathlib import Path
import os,sys,json,math,hashlib,re
os.environ.update(MUJOCO_GL='osmesa',LP_NUM_THREADS='2',OPENBLAS_NUM_THREADS='1')
import mujoco as mj
from PIL import Image, ImageDraw,ImageFont, ImageOps
import numpy as np
def load(f):return json.loads(f.read_text())
def setup():
 xml=re.sub('meshdir="[^"]+"','meshdir="'+str(Path('private/assets').resolve())+'"',Path('private/world.xml').read_text())
 m=mj.MjModel.from_xml_string(xml)
 return m
def data(path):
 sc=load(path/'schema.json')
 return np.memmap(path/'physics.f64',dtype='<f8',mode='r').reshape(-1,sum(sc['widths']))
def makeview(m,width,height):
 m.vis.global_.offwidth=width;m.vis.global_.offheight=height
 r=mj.Renderer(m,height=height,width=width)
 d=mj.MjData(m)
 def shot(row,az=180,el=-46,dist=.98,target=(.446,.054,.87)):
  d.qpos[:]=row[1:m.nq+1];mj.mj_forward(m,d)
  c=mj.MjvCamera();mj.mjv_defaultCamera(c)
  c.lookat[:]=target;c.azimuth=az;c.elevation=el;c.distance=dist
  r.update_scene(d,camera=c)
  return Image.fromarray(r.render())
 return shot,r
def test():
 x=data(Path('checks/checkio2/driver'));m=setup()
 print(m.nq,[m.joint(i).name for i in range(m.njnt)],m.vis.global_.fovy)
 shot,r=makeview(m,480,340)
 canvas=Image.new('RGB',(1440,680))
 for i,(az,el,dist) in enumerate([(180,-46,.97),(205,-48,.99),(150,-40,1.05),(170,-61,1.03),(215,-33,1.05),(135,-47,1.05)]):
  im=shot(x[-1],az,el,dist);canvas.paste(im,(480*(i%3),340*(i//3)))
 canvas.save('figures/test.jpg',quality=87)
 r.close()
if __name__=='__main__':test()
