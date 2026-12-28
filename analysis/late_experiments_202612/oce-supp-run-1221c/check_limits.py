from pathlib import Path
import json,tempfile,sys
import harness as H
from time_policy import limits
from contracts import public_text
tasks={'system':150,'valve':150,'repeat':240,'stairs':180,'panel':90,'sound':90}
real=H.setup
class Clock:
 def __init__(self):self.d=self;self.t=0;self.qpos=H.np.zeros(9);self.events=set();self.press=set();self.levels=[(1,.25)]
 def state(self):return dict(t=self.t/50,q=self.qpos.tolist())
 def step(self,a):self.t+=1;return self.state()
def setup(task,i,w):
 return dict(side=1,tag='x',temp={1:72,-1:42},index=0,sound={'file':'unused','label':'normal'}),Clock(),dict(station=[1.35,0])
stub="""import sys,json,resource
assert resource.getrlimit(resource.RLIMIT_CPU)[0]==CPU
for line in sys.stdin:
 t=json.loads(line)['t']
 if t>=END:
  print('{"done":{}}');break
 print('{"velocity":[0,0,0]}')
"""
def run(task,end,clock,frames=False):
 i=0 if task in ('stairs','panel') else -1
 b=limits(task)
 src=stub.replace('==CPU','=='+str(b['cpu_s'])).replace('>=END','>='+str(end))
 if task=='panel' and not clock:src=src.replace('"velocity":[0,0,0]','"control":[0,0,0,-1.57079,0,1.57079,-0.7853,255]')
 H.setup=setup if clock else real
 out=root/(task+('-clock-' if clock else '-physics-')+str(end))
 r=H.evaluate(task,i,src,out,frames=frames)
 print(task,'clock' if clock else 'physics',end,r['simulation_seconds'],r['steps'],r['status'],round(r['seconds'],3),flush=True)
 n=min(end,tasks[task])
 assert r['status']==('done' if end<=tasks[task] else 'timeout') and r['steps']==round(n*50) and not r['success'],r
 assert json.loads((out/'metadata.json').read_text())['limits']==b
 if frames:assert (out/'00000.png').exists() and not (out/'render_error.txt').exists()
with tempfile.TemporaryDirectory(dir='checks') as name:
 root=Path(name)
 for k,s in tasks.items():
  assert ('最长 %d 仿真秒'%s) in public_text(k,True)
  run(k,s,True);run(k,s+1,True)
 run('panel',.4,False,True)
 for k in sys.argv[1:]:run(k,tasks[k],False)
 print('PASS')

