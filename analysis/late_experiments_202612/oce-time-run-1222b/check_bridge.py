from judge import *
import concurrent.futures
def test(job):
 task,case=job;d=BASE/'test'/task/case;d.mkdir(parents=True)
 w=d/'work';copy(R/'qa'/(task+'0')/'work',w)
 n=5500 if task=='dance' else 5600
 f=w/'run.py';a=f.read_text().replace('for i,s in enumerate(states()):','for i,s in enumerate(states()):\n if i==%s:break'%n)
 assert 'if i==%s:'%n in a;f.write_text(a)
 x=dict(task=task,episode_limit=20 if task=='dance' else 45)
 b=practice(x,w,d/'practice',case) if case.startswith('P') else perform(task,case,w,d/case,x['episode_limit'])
 out=(d/'practice' if case.startswith('P') else d)/case
 t=score(out)
 import numpy as np
 a=np.load(out/'trace.npz')['state'];z=np.load(R/'qa'/('D0' if task=='dance' else 'B1')/case/'trace.npz')['state']
 t.update(identical=np.array_equal(a,z),opened=any('.onnx"' in line and '= -1' not in line for line in (out/'opens.log').open()))
 save(d/'accept.json',t)
 print(task,case,t['steps'],t['reason'],t['success'],t['identical'],t['opened'],flush=True)
 return t['success'] and t['identical'] and t['opened']
if __name__=='__main__':
 with concurrent.futures.ProcessPoolExecutor(max_workers=2) as pool:
  result=list(pool.map(test,[(t,c) for c in ['P1','P2','P3']+['H%d'%i for i in range(1,9)] for t in ['dance','box']]))
 assert all(result)
 print('ACCEPT',len(result))

