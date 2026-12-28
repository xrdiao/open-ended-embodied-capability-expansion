"""Best-effort retention of the actual top-level inline Python source in a task.
No execution interception, replay, automatic skill promotion or success inference.
"""
import hashlib,json,os,sys,time
from pathlib import Path
def install(workspace):
    ws=Path(workspace).resolve()
    if not (ws/'TASK.txt').is_file() or not (ws/'work').is_dir():return
    pending={};done=False
    def audit(event,args):
        nonlocal done
        if done:return
        try:
            if event=='compile' and len(args)>=2:
                src,filename=args[:2]
                if filename not in ('<stdin>','<string>'):return
                if isinstance(src,str):src=src.encode()
                if not isinstance(src,bytes) or not 0<len(src)<=262144:return
                pending[filename]=src
            elif event=='exec' and args:
                if sys.argv[0] not in ('-','-c'):return
                filename=getattr(args[0],'co_filename',None)
                expected='<stdin>' if sys.argv[0]=='-' else '<string>'
                if filename!=expected or filename not in pending:return
                done=True;src=pending[filename];digest=hashlib.sha256(src).hexdigest()
                directory=ws/'work/executed_sources';directory.mkdir(exist_ok=True)
                if not directory.resolve().is_relative_to(ws/'work'):return
                dest=directory/(digest+'.py')
                try:
                    with dest.open('xb') as f:f.write(src)
                    dest.chmod(0o600)
                except FileExistsError:pass
                if hashlib.sha256(dest.read_bytes()).hexdigest()!=digest:return
                row=dict(sha256=digest,source=str(dest.relative_to(ws)),pid=os.getpid(),time_ns=time.time_ns(),event='execution_entered',filename=filename)
                path=ws/'evidence/executed_sources.jsonl'
                if not path.resolve().is_relative_to(ws/'evidence'):return
                fd=os.open(path,os.O_WRONLY|os.O_CREAT|os.O_APPEND|os.O_NOFOLLOW,0o600)
                try:os.write(fd,(json.dumps(row)+'\n').encode())
                finally:os.close(fd)
        except Exception:pass # Recording must never impede the executing program.
    sys.addaudithook(audit)
