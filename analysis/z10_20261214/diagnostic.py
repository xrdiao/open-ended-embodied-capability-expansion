from host import *
import host
from types import SimpleNamespace
import hashlib
def trial(d,req):
 assert req['name']=='robot'
 t,c=req['arguments']['command'].split('-');t=t.lower()
 assert t in ['t','u'] and c in ['on','off']
 src=R/'diagnosis'/t
 w=d/'work'
 shutil.copytree(src,w,symlinks=True)
 code=(A/'wheel_server.py').read_text()
 assert code.count('self.enabled = False')>=1
 if c=='on':code=code.replace('self.enabled = False','self.enabled = True',1)
 # Same version of server module and paths; replace the constructor default only.
 stub=d/'sim.py'
 stub.write_text("import sys\nsys.path.insert(0,"+repr(str(A))+")\n"+code)
 original=host.sp.Popen
 def invoke(args,**kw):
  if args[:2]==['bash','-c']:
   args[2]=args[2].replace('robots/portfolio/wheel_server.py',str(stub))
  return original(args,**kw)
 host.sp=SimpleNamespace(Popen=invoke,STDOUT=sp.STDOUT,TimeoutExpired=sp.TimeoutExpired)
 ans=host.run('n',w,d,'bash run.sh',1.35)
 rows=[json.loads(l) for l in (d/'trace').read_text().splitlines()]
 last=rows[-1];gap=1.35-last[2]
 drift=max(math.dist(r[2:4],last[2:4]) for r in rows if r[1]>=last[1]-1)
 measure=dict(session=t,start_enabled=c=='on',rc=ans['rc'],final_gap=gap,max_lateral=max(abs(r[3]) for r in rows),last_second_drift=drift,min_gap=1.35-max(r[2] for r in rows),files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (src/'run.sh',src/'approach.py',d/'trace',d/'out',stub)})
 (d/'comparison.json').write_text(json.dumps(measure,indent=2))
 return ans
if __name__=='__main__':
 t,u=sys.argv[1:3];assert t=='n';d=R/'logs'/t/u
 try:ans=trial(d,json.loads((d/'req').read_text()))
 except Exception:
  (d/'exception').write_text(traceback.format_exc());ans=dict(error='diagnostic infrastructure error')
 (d/'end').write_text(str(time.time()));(d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
