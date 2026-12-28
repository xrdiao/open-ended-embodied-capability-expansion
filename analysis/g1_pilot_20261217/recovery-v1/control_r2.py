import json
import os
from pathlib import Path
import sys
import time

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]/'oce-g1-pilot-20261217'/'recovery-v1'
PLAN=[row['id'] for row in json.loads((HERE/'ATTEMPTS.json').read_text())]

def read(path):
    return json.loads(path.read_text()) if path.is_file() else None

def write(path,value):
    tmp=path.with_name(f'.{path.name}.{os.getpid()}')
    tmp.write_text(json.dumps(value,indent=2,ensure_ascii=False)+'\n')
    tmp.replace(path)

def state(seat):
    folder=ROOT/'logs'/seat
    deadline=folder/'deadline'
    dest=ROOT/'eval'/seat
    in_flight=sorted(p.name for p in folder.iterdir() if p.is_dir() and not (p/'res').exists())
    compat=dest/'compat-py310'
    eval_dir=compat if compat.is_dir() else dest
    evaluation=read(eval_dir/'terminal.json')
    info={}
    if evaluation:
        for label, attempts in evaluation['starts'].items():
            complete=next((x for x in attempts if x['complete']),None)
            if complete:
                info[label]=read(eval_dir/complete['attempt']/'result.json')
    return dict(seat=seat, admitted=(ROOT/'dispatch'/f'{seat}.admitted').is_file(),
                deadline=float(deadline.read_text()) if deadline.exists() else None,
                deadline_closed=(folder/'deadline_closed').exists(),
                no_entrypoint=(folder/'no_entrypoint').exists(), active_requests=in_flight,
                frozen=read(folder/'freeze.json'), eval=evaluation, results=info,
                eval_failure=read(eval_dir/'failure.json'), eval_directory=str(eval_dir),
                admitted_at=read(ROOT/'dispatch'/f'{seat}.admitted'))

def main():
    op,seat=sys.argv[1:3]
    assert seat in PLAN
    dispatch=ROOT/'dispatch'
    if op=='admit':
        import fcntl
        with (dispatch/'lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            path=dispatch/f'{seat}.admitted'
            if not path.exists():
                for before in PLAN[:PLAN.index(seat)]:
                    assert (dispatch/f'{before}.admitted').is_file(),before
                active=[other for other in PLAN if
                        (dispatch/f'{other}.admitted').is_file() and
                        not (dispatch/f'{other}.closed.json').is_file()]
                assert len(active)<2,active
                assert (HERE/'concurrency.sha256').is_file()
                assert (HERE/'recovery.sha256').exists()
                assert (ROOT/'preflight'/'verified.json').exists()
                write(path,dict(seat=seat,at=time.time(),evidence=json.load(sys.stdin)))
    elif op=='close':
        path=dispatch/f'{seat}.closed.json'
        if not path.exists():
            write(path,json.load(sys.stdin))
    elif op!='state':
        raise ValueError(op)
    return state(seat)

if __name__=='__main__':
    os.umask(0o077)
    print(json.dumps(main(),ensure_ascii=False))
