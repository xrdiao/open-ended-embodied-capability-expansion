import ast, collections, sys, json
from pathlib import Path
import numpy as np
D=Path("artifact-cache")
def read(i):
    return [ast.literal_eval(line) for line in (D/f"reference_prone_{i}.txt").read_text().splitlines() if line]
def grid(seed, best):
    lo=[.9,.85,.04,7,.035,140,62,0,-.05,.68,.35,-.09]
    hi=[1.65,1.5,.39,28,.10,350,144,.65,.36,1.05,1.,.07]
    rng=np.random.default_rng(seed)
    tasks=[tuple(v[1:14]) for v in best[:16]]
    for i in rng.choice(len(best),size={2:185,3:130}[seed]):
        x=best[i][1:14]
        tasks.append((x[0],*np.clip(np.asarray(x[1:])+rng.normal(0,(np.asarray(hi)-lo)*.13),lo,hi)))
    return tasks
def recover(seed):
    done=collections.Counter(tuple(r[1:14]) for r in read(seed))
    history=read(1)
    pools={}
    for k in range(35,len(history)+1):
        b=sorted(history[:k],key=lambda r:r[0])[:35]
        pools.setdefault(tuple(tuple(r[1:14]) for r in b),[]).append(k)
    good={}; err=999
    for b,ks in pools.items():
        tasks=grid(seed,[[0,*t] for t in b])
        missed=sum((done-collections.Counter(tasks)).values())
        if missed<err:err=missed;closest=ks
        if missed==0: good[tuple(tasks)]=ks
    print(seed,len(good),'matches',err,'unmatched',closest[0],closest[-1],flush=True)
    if len(good)!=1:return
    tasks=next(iter(good))
    todo=[]
    for t in tasks:
        if done[t]:done[t]-=1
        else:todo.append(t)
    assert not +done
    print(seed,len(tasks),len(todo),'pending',flush=True)
    if '--run' not in sys.argv:return
    from multiprocessing import Pool
    from functools import partial
    import prone_reference as pr
    pr.initialize()
    with (D/f'reference_prone_{seed}.txt').open('a',buffering=1) as log,Pool({2:6,3:5}[seed],initializer=pr.initialize) as pool:
        for row in pool.imap_unordered(partial(pr.evaluate,robust=True,collision=seed==3),todo):
            print(repr(row),file=log)
    print('finished',seed,flush=True)
recover(int(sys.argv[1]))
