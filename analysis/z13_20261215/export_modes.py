"""Summarize controller modes in the original 2 ms formal traces without running any controller."""
from pathlib import Path
import numpy as np,csv,hashlib,json
z=Path(__file__).resolve().parent
d=z.parents[2]/'oce-z13-20261215/eval'
p=z.parents[2]/'oce-paper-20261212/v10-source/data/z13'
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
rows=[]
for r in csv.DictReader((p/'scores.csv').open()):
 tag=r['session']
 folder=d/tag/str(['supine','h1'].index(r['pose']))
 assert sha(folder/'result.json')==r['result_sha']
 score=json.loads((folder/'result.json').read_text())
 x=np.load(folder/'trace.npz')['measures']
 mode=x[:,9].astype(int)
 assert np.all(np.isin(mode,[0,1,2])) and np.all(mode==x[:,9])
 start=score['exit_index']
 assert np.allclose(np.diff(x[:,0]),.002) and np.isclose(x[start,0],score['exit_sim_time'])
 seq=mode[np.r_[True,np.diff(mode)!=0]]
 def name(m):return ('damp','low','high')[m]
 rows.append(dict(session=tag,pose=r['pose'],n=len(mode),damp=int(sum(mode==0)),low=int(sum(mode==1)),high=int(sum(mode==2)),at_exit=name(mode[start]),end=name(mode[-1]),mode_sequence=' '.join(map(name,seq)),trace_sha256=sha(folder/'trace.npz')))
with (p/'modes.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
for arm in 'abcd':
 ids=sorted(set(r['session'] for r in rows if r['session'].startswith(arm)))
 print(arm,ids,'low both',sum(all(r['low']>0 for r in rows if r['session']==tag) for tag in ids))
