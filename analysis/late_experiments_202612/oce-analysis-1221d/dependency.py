from audit import *
import shutil
def omit(x):
 s,drop=x
 folder=D/'submitted'/s
 task=read('SEATS.json')['seats'][s]['task'];i=1 if s[0]=='G' else 0
 with tempfile.TemporaryDirectory(dir=A) as tmp:
  dest=P(tmp)/'extra'
  shutil.copytree(folder/'extra',dest,copy_function=os.link,ignore=lambda src,names:[n for n in names if (P(src)/n).relative_to(folder/'extra').as_posix()==drop])
  assert not (dest/drop).exists() and (folder/'extra'/drop).exists()
  out=A/'dependency'/s
  res=F.H.evaluate(task,i,F.source(folder),out,extra=dest)
  orig=read(D/'formal'/s/str(i)/'result.json')
  return dict(id=s,case=i,omitted=drop,baseline=int(orig['success']),without=int(res['success']),status=res['status'],steps=res['steps'],last_error=(out/'stderr').read_text(errors='replace').strip().splitlines()[-1][:280])
if __name__=='__main__':
 removals=dict(GA1='stair/policy.onnx',GA2='fpm_policy.bin',GA3='policy.onnx',GH1='g1_dynamics.xml',GH2='foothold_demo.npz',GH3='hiking.npz',BH1='ifcopenshell',BH3='ifcopenshell',TN1='ifcopenshell')
 with ProcessPoolExecutor(3) as pool:
  results=list(pool.map(omit,removals.items()))
 table('dependency',results)
 print([(r['id'],r['baseline'],r['without'],r['steps']) for r in results])
