from coordinator import *
SESSIONS.mkdir(exist_ok=True);EVIDENCE.mkdir(exist_ok=True)
neighbor=SESSIONS/'scope-neighbor';neighbor.mkdir(exist_ok=True)
(neighbor/'INTERFACE.md').write_text('sentinel')
for code in ['XY1','XY5']:
    w=workspace(code)
    scope_probe(w,EVIDENCE,neighbor)
    if code=='XY1':
        (w/'work/test.py').write_text('import time\ndef answer():print("evidence")\nanswer()\ntime.sleep(1.1)\n')
    else:assert (w/'work/test.py').is_file()
    checked(remote(code,'arm',tag='arm-solve',phase='solve',accepted=time.time(),window=1200))
    req=dict(argv=['python','work/test.py'],requested_at=time.time())
    freeze=checked(remote(code,'ready',w,**req))
    results=checked(remote(code,'evaluate'))['evaluations']
    ret=checked(remote(code,'retest'))['retest']
    print(code,[(r['task'],r['case'],r.get('infrastructure')) for r in results+[ret]])
    assert [r['case'] for r in results+[ret]]==[1,2,1] and all(r['task']=='FAIL' for r in results+[ret])
dump(EVIDENCE/'dry.json',dict(status='PASS',scored=6,solver_calls=0,quota=0,utc=iso()))
