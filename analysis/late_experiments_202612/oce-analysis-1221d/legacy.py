from pathlib import Path as P
import finish as F, os,json,sys,hashlib,shutil
from concurrent.futures import ProcessPoolExecutor
A=P(__file__).resolve().parent
D=P.cwd()
C=D.with_name('oce-supp-run-1221c')
old=['BB1','BB2','GB1']
def oldjob(t):
 s,i=t
 d=A/'legacy/formal'/s/str(i)
 x=C/'submitted'/s
 task='stairs' if s[0]=='G' else 'system'
 res=F.H.evaluate(task,i,F.source(x),d,extra=x/'extra',prior=F.prior(x))
 return dict(id=s,case=i,task=task,source=s,success=res['success'],status=res['status'])
if __name__=='__main__':
 for f in ['sim.py','harness.py','time_policy.py','private/stairs.json','private/ifc/keys.json','assets/go2_policy.onnx','assets/velocity/policy.onnx']:
  assert F.digest(C/f)==F.digest(D/f),f
 for f in (D/'private/ifc').glob('*.ifc'):assert F.digest(f)==F.digest(C/f.relative_to(D))
 for s in old:
  assert F.hashdir(C/'submitted'/s)==F.read(C/'frozen'/(s+'.json'))['sha256']
  assert not F.read(C/'SEATS.json')['seats'][s]['online']
  assert F.read(C/'runner/dispatch'/(s+'.closed.json'))['classification']=='frozen'
 with ProcessPoolExecutor(3) as pool:
  rows=list(pool.map(oldjob,[(s,i) for s in old for i in (range(1,9) if s[0]=='G' else range(16))]))
 (A/'legacy/results.json').write_text(json.dumps(rows))
 for s in old:print(s,sum(r['success'] for r in rows if r['id']==s))
 for n in ['assets','private','public']:(A/'legacy'/n).symlink_to(D/n)
 os.chdir(A/'legacy')
 for s in old:
  for ok in (True,False):
   r=next((r for r in rows if r['id']==s and r['success']==ok),None)
   if r:F.capture(r)
 print('PASS')
