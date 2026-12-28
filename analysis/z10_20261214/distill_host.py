from host import *
from experience import stage,register
def prepare():
 logs=P.parent/'oce-z9-20261214/logs/g'
 old=[(logs/key/'out').read_text() for key in ('049b069cb3674f2fab4f986a17f60725','06329430dcd94d6cb0d3033a287fafa1')]
 w=(R/'logs/w/37d7f54d66b6486484d0a1a76f384f86/out').read_text()
 stage(R/'experience-y',{'legged':('Go2 EDU sign approach, two public practice transcripts','\n---\n'.join(old)),'wheeled':('Create 2 bumper, reverse, turn, one practice transcript',w)})
def isolate(work,command,testing=False):
 args=base_command(E,private_network=True)
 i=args.index(str(E));del args[i-1:i+2]
 args+=['--unsetenv','CONDA_PREFIX','--setenv','PATH','/usr/bin:/bin','--ro-bind' if testing else '--bind',str(work),'/work','--chdir','/work']
 if not testing:args+=['--ro-bind',str(R/'experience-y'),'/evidence']
 p=sp.run(args+['--','bash','-c',command],stdout=sp.PIPE,stderr=sp.STDOUT,timeout=30)
 return dict(rc=p.returncode,output=p.stdout.decode(errors='replace')[-4200:])
def act(t,d,req):
 assert t=='y'
 work=R/'ws'/t;work.mkdir(exist_ok=True)
 if req['name']=='shell':return isolate(work,req['arguments']['command'])
 if req['name']!='submit':return {'error':'no robot for distillation'}
 def execute(files,entry):
  folder=d/('unit-'+str(time.time_ns()));folder.mkdir()
  for name,raw in files.items():(folder/name).write_bytes(raw)
  return isolate(folder,'python3 '+entry,True)
 try:out=register(R/'experience-y',work,R/'candidates',execute)
 except (OSError,ValueError,TypeError) as e:return dict(error=str(e))
 if out['accepted']:(d/'submitted').write_text(str(time.time()))
 return out
if __name__=='__main__':
 if sys.argv[1]=='prepare':prepare();sys.exit()
 t,u=sys.argv[1:3];d=R/'logs'/t/u
 try:ans=act(t,d,json.loads((d/'req').read_text()))
 except Exception:
  (d/'exception').write_text(traceback.format_exc());ans=dict(error='distillation infrastructure failure')
 (d/'end').write_text(str(time.time()));(d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
