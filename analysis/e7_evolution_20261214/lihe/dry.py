from coordinator import *
seed=init()
code='DRY'
w=public_workspace(code,'solve','G1','R',EVIDENCE/'relay/CHECK/oce7-CHECK-seed/output.tar')
assert {n:list_files(w/n) for n in MUTABLE}==seed
for n in MUTABLE:
    shutil.rmtree(w/n);(w/n).mkdir()
(w/'work/test.sh').write_text('#!/bin/bash\nset -e\nmkdir -p work/logs\necho "$1" >>work/logs/merged\ncat work/logs/merged\nif [[ $(wc -l <work/logs/merged) == 1 ]];then exit 75;fi\n')
(w/'work/test.sh').chmod(0o755)
scope_probe(w,EVIDENCE,SESSIONS/'scope-neighbor')
checked(remote(code,'arm',phase='solve',accepted=time.time(),window=300))
def run(w,action,*args):
    p=subprocess.Popen(['./session',action,*args,'--','./work/test.sh','trial'],cwd=w,stdout=subprocess.PIPE)
    for _ in range(60):
        pending=[q for q in (w/'.bridge').glob('*.request.json') if not q.with_name(q.name.replace('request','result')).exists()]
        if pending:break
        time.sleep(.1)
    q=pending[0];name=q.name.split('.')[0]
    ans=checked(execute(w,code,dict(read(q),id='dry-'+name,requested_at=q.stat().st_mtime),name,True))
    print(p.communicate(timeout=10)[0].decode()[-320:])
    return ans
a=run(w,'practice','--pose','prone')
b=run(w,'practice','--pose','side')
assert len(list((w/'evidence').glob('practice_*')))==2 and (w/'work/logs/merged').read_text().count('trial')==2
run(w,'ready')
spec=checked(remote(code,'frozen'))
u=public_workspace(code,'reuse','G1','retained',EVIDENCE/'relay/DRY/oce7-DRY-frozen/output.tar')
dump(u/'REPLAY.json',spec['entry'])
checked(remote(code,'arm',tag='arm-reuse',phase='reuse',accepted=time.time(),window=300))
r=run(u,'replay')
assert r['frozen_source_matches_before_run'] and r['run_ids'] and a['exit_code']!=0 and b['exit_code']==0
dump(EVIDENCE/'preflight.json',dict(status='PASS',times=iso(),practice=[a,b],reuse=r,seed=seed,formal_quota_used=0,practice_quota_used=0))

