"""Only sysu runs public code. Never use the host shell as a fallback."""
import os, signal, sys, time, subprocess, json, shutil
from pathlib import Path
M=Path(__file__).resolve().parent
R=M.parent
sys.path.insert(0,str(R/'platform/infrastructure'))
from public_execution import base_command
def command(ws,cmd,offline=False):
    assert ws.parent==M/'sessions' and ws.resolve()==ws and ws.is_dir()
    args=base_command(Path(sys.executable).resolve().parent.parent,private_network=offline)
    args+=['--bind',str(ws),str(ws),'--chdir',str(ws),'--setenv','PATH','/usr/bin:/bin']
    if (M/'runtime').is_dir():
        args+=['--ro-bind',str(M/'runtime'),'/opt/oce-py','--setenv','LD_LIBRARY_PATH','/opt/oce-py','--setenv','PYTHONPATH','/opt/oce-py']
        args+=["--ro-bind",str(M/"runtime"),"/usr/local/lib/python3.10/dist-packages"]
    if offline:
        args+=['--ro-bind',str(M/'recover.py'),'/opt/recover.py']
    return args+['--','/bin/bash','-c',cmd]
def probe(ws,out,prior):
    cmd="test -r INTERFACE.md && test -w work && test ! -e ../../evidence && test ! -e ../../../lan.token && test ! -e ../../../queue && test ! -e ../scope-neighbor/INTERFACE.md && echo public-scope-ok"
    p=subprocess.run(command(ws,cmd),capture_output=True,text=True,timeout=15)
    (out/'sysu-scope.json').write_text(json.dumps(dict(rc=p.returncode,stdout=p.stdout,stderr=p.stderr,workspace=str(ws))))
    if p.returncode:raise RuntimeError(p.stderr or 'public mount failed')
def job(seed,run=False):
    return 'export PYTHONPATH=artifact-cache/localdeps/.localdeps:/opt/oce-py:$PWD/artifact-cache; exec python3 -Bu /opt/recover.py '+str(seed)+(' --run' if run else '')
if __name__=='__main__':
    w=M/'sessions/solve-C1'
    probe(w,M,None)
    for cmd in ['python3 -B -c "import sys; print(sys.version)" ; curl -sSI --max-time 8 https://pypi.org/simple/ | head -1', 'PYTHONPATH=artifact-cache/localdeps/.localdeps:/opt/oce-py:$PWD/artifact-cache python3 -B -c "import prone_reference as p, scipy; print(p.mj.__version__,p.np.__version__,scipy.__version__);p.initialize();print(len(p.clips))"',job(2),job(3)]:
        subprocess.run(command(w,cmd,cmd.startswith('export')),check=True)
