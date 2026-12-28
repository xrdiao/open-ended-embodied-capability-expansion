from host import *
from experience import stage,register
def prepare():
 view=R/'experience-y'
 sources=json.loads((view/'index.json').read_text())['sources']
 exports={k:(v['context'],(view/(k+'.txt')).read_text()) for k,v in sources.items()}
 for fn in sorted((R/'logs/n').glob('*/comparison.json')):
  meta=json.loads(fn.read_text())
  if meta['session']!='u':continue
  raw=(fn.parent/'out').read_text(errors='replace')
  lines=[l for l in raw.splitlines() if l.startswith(('INITIAL','DRIVE','STOP','FINAL','SETTLE'))]
  key='mobile_'+str(len(exports)-1)
  exports[key]=('TurtleBot3 public approach log, request 40 cm clearance with 6 cm tolerance','\n'.join(lines))
 stage(R/'experience-z',exports,R/'candidates/e9ba100e5853928aa6bde16851f1db0618de1739f2ef76e090def536b6dc293d')
def isolate(work,command,testing=False):
 args=base_command(E,private_network=True)
 i=args.index(str(E));del args[i-1:i+2]
 args+=['--unsetenv','CONDA_PREFIX','--setenv','PATH','/usr/bin:/bin','--ro-bind' if testing else '--bind',str(work),'/work','--chdir','/work']
 if not testing:args+=['--ro-bind',str(R/'experience-z'),'/evidence']
 p=sp.run(args+['--','bash','-c',command],stdout=sp.PIPE,stderr=sp.STDOUT,timeout=30)
 return dict(rc=p.returncode,output=p.stdout.decode(errors='replace')[-4200:])
def act(t,d,req):
 assert t=='z'
 work=R/'ws'/t;work.mkdir(exist_ok=True)
 if req['name']=='shell':return isolate(work,req['arguments']['command'])
 if req['name']!='submit':return {'error':'no robot for distillation'}
 def execute(files,entry):
  folder=d/('unit-'+str(time.time_ns()));folder.mkdir()
  for name,raw in files.items():(folder/name).write_bytes(raw)
  return isolate(folder,'python3 '+entry,True)
 try:out=register(R/'experience-z',work,R/'candidates',execute)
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
