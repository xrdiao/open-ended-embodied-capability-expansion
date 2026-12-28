"""Build height traces in SI units from recorded diagnostic pairs."""
from pathlib import Path
import numpy as np,json
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z11-20261214'/'contrast'
out={}
for k in ['a0','a1','b0','b1']:
 d=R/(k+'-full')
 j=json.loads((d/'result.json').read_text())
 if not j['fork'].get('equal'):continue
 z=np.load(d/'fork.npz')
 ref=z['switch']
 assert np.array_equal(ref,np.load(d/'trace.npz')['measures'][j['fork']['index']:])
 ts=ref[:,0]-j['fork']['sim_s']
 pick=np.where(ts<=8.0)[0][::10]
 out[k]=dict(exit=round(j['exit_sim_time']-j['fork']['sim_s'],4),t=ts[pick].round(4).tolist(),switch=ref[pick,1].round(5).tolist(),release=z['release'][pick,1].round(5).tolist())
(Z/'heights.json').write_text(json.dumps(out,separators=(',',':')))
