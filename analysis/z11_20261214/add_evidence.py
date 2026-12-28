from pathlib import Path
import numpy as np,json,hashlib
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z11-20261214'
D=Z.parents[2]/'oce-paper-20261212'/'v8-source'/'data'/'z11'
def digest(a):return hashlib.sha256(a.tobytes(order='C')).hexdigest()
def reduce(r):
 t,h,b,g,l,rgt,x,v,w,mode=r.T
 mask=(h>=.65)&(b<=25)&(g<=20)&(l>10)&(rgt>10)&(x<5)&(v<.2)&(w<.6)
 return dict(digest=digest(r),height_mm=np.rint(h*1000).astype(int).tolist(),stance=''.join('1' if b else '0' for b in mask),count=len(r),t0=t[0])
data={}
for tag in 'ab':
 for i in '01':
  k=tag+i
  rec=data[k]={}
  for condition in ['formal','full','zero']:
   d=R/'eval'/tag/i if condition=='formal' else R/'contrast'/(k+'-'+condition)
   a=np.load(d/'trace.npz')['measures']
   j=json.loads((d/'result.json').read_text())
   rec[condition]=dict(**reduce(a),exit=j['exit_index'])
   if condition=='full':
    pair=np.load(d/'fork.npz')
    rec['release']=reduce(pair['release'])
    rec['switch']=reduce(pair['switch'])
    ix=j['fork']['index']
    rec['observed_suffix_digest']=digest(a[ix:])
    rec['switch_index']=ix
(D/'series.json').write_text(json.dumps(data,separators=(',',':')))
