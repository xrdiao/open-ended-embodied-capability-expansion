from pathlib import Path as P
import datetime as dt,hashlib,json,os,re,subprocess as sp,time
ROOT=P(__file__).resolve().parents[1]
def digest(b):return hashlib.sha256(b).hexdigest()
def parse(s):
 d=dt.datetime.fromisoformat(s.replace('Z','+00:00'))
 if not d.tzinfo:raise ValueError
 return d
def eligible(r,cut):
 try:return bool(cut and r['proof'] and re.fullmatch('[0-9a-f]{64}',r['sha']) and parse(r['time'])<=parse(cut))
 except (KeyError,TypeError,AttributeError,ValueError):return False
def isolated(work):
 # No native terminal, provider search or host mounts. The only writable persistent directory is session-local.
 cmd=['/usr/bin/bwrap','--unshare-all','--die-with-parent','--new-session','--clearenv','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--bind',str(work.resolve()),'/work','--chdir','/work','--ro-bind',str(ROOT/'.runtime'),'/runtime']
 for k in ['/usr','/bin','/lib','/lib64','/etc/ld.so.cache','/etc/alternatives']:cmd+=['--ro-bind',k,k]
 for k,v in dict(PATH='/runtime/bin:/usr/bin:/bin',HOME='/tmp',LANG='C.UTF-8',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1').items():cmd+=['--setenv',k,v]
 return cmd
class Access:
 def __init__(self,catalog,group,root):
  self.base=P(catalog);self.log=root/'requests.jsonl';self.work=root/'work'
  self.work.mkdir(parents=True)
  self.cut=json.loads((self.base/'cutoffs.json').read_text())[group]
  self.visible=[r for r in json.loads((self.base/'manifest.json').read_text()) if eligible(r,self.cut)]
  self.v={}
  for r in sorted(self.visible,key=lambda r:parse(r['time'])):
   for u in [r['url'],r['path'],r['alias']]:
    if u:self.v[u]=r
 def save(self,op,q,rows):
  plain=[{k:r[k] for k in ('url','path','size','sha')} for r in rows]
  with self.log.open('a') as f:f.write(json.dumps(dict(at=time.time(),op=op,q=q,rows=[{k:r[k] for k in ('url','time','proof','sha','size','path')} for r in rows],response=digest(json.dumps(plain).encode())))+'\n')
  return plain
 def search(self,q):
  terms=re.findall('[a-z0-9]+',q.lower())[:16]
  def score(r):
   v=r['title'].lower();n=r['path'].lower()
   return sum(1+2*(t in n) for t in terms if t in v or t in n)
  found=[(score(r),r) for r in self.visible]
  return self.save('search',q,[r for n,r in sorted(found,key=lambda x:(-x[0],x[1]['path'])) if n>0][:40])
 def list(self,prefix):
  return self.save('list',prefix,[r for r in self.visible if r['path'].startswith(prefix)][:200])
 def fetch(self,q):
  r=self.v.get(q)
  if not r:return self.save('fetch',q,[])
  b=(self.base/'objects'/r['sha']).read_bytes()
  if len(b)!=r['size'] or digest(b)!=r['sha']:
   self.save('integrity-error',q,[]);raise ValueError('damaged copy')
  # No user-chosen destination, stopped shell between requests; no following symlinks.
  d=self.work/'resources';d.mkdir(exist_ok=True)
  for part in P(r['path']).parts:
   if d.is_symlink() or not d.resolve().is_relative_to(self.work):raise ValueError
   d=d/part
   if d.name!=P(r['path']).name:d.mkdir(exist_ok=True)
  if d.is_symlink():raise ValueError
  if d.exists():
   if not d.is_file() or digest(d.read_bytes())!=r['sha']:raise ValueError
  else:
   with d.open('xb') as f:f.write(b)
  return self.save('fetch',q,[r])
 def shell(self,command):
  return sp.run(isolated(self.work)+['bash','--noprofile','--norc','-c',command],stdin=sp.DEVNULL,capture_output=True,timeout=100)
# App server must run with no shell or plugin tools, bridge search/list/fetch/shell only through this object.
FLAGS=['--disable','shell_tool','--disable','plugins','--disable','remote_plugin','--disable','apps','--disable','multi_agent_v2','--disable','code_mode','--disable','code_mode_only','-c','web_search="disabled"']
THREAD=dict(useSearchMcp=False,sandbox='read-only',approvalPolicy='never',allowProviderModelFallback=False)
