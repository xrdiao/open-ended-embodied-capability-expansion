from pathlib import Path
import numpy as np,json,sys
d=Path(sys.argv[1])
t,h,b,g,l,rgt,x,v,w,mode=np.load(d/'trace.npz')['measures'].T
stamp=np.load(d/'wall_ns.npy')
stance=(h>=.65)&(b<=25)&(g<=20)&(l>10)&(rgt>10)&(x<5)&(v<.2)&(w<.6)
e=int((d/'exit_ns').read_text())
a=np.searchsorted(stamp,e)
z=np.searchsorted(t,t[a]+3) if a<len(t) else len(t)
s=json.loads((d/'evaluation.json').read_text())
ok=bool(z<len(t) and stance[a:z+1].all())
print(json.dumps(dict(exit_index=int(a),exit_sim_time=float(t[a]) if a<len(t) else None,sample_n=int(len(t)-a),span_s=float(t[-1]-t[a]) if a<len(t) else 0.,post_exit_stance=ok,sustained=bool(ok and s['task_status']=='PASS' and not s['fell_back_after_success'] and int((d/'rc').read_text())==0))))
