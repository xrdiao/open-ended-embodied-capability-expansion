"""Only controller-side resource requests. No agent shell, credentials or arbitrary URLs."""
import re,subprocess,tempfile,json,urllib.request as u,urllib.parse as url,hashlib,shutil
from pathlib import Path
def fetch(enabled,kind,query,dest):
 if enabled is not True:raise PermissionError('external sources disabled')
 if not re.fullmatch(r'[a-zA-Z0-9_./+ =-]{1,120}',query) or '..' in query:raise ValueError('invalid request')
 if kind=='wheel':
  if not re.fullmatch(r'[A-Za-z0-9][a-zA-Z0-9_.-]*(==[0-9][a-zA-Z0-9_.-]*)?',query):raise ValueError('package')
  subprocess.run(['uv','--no-config','pip','install','--python','/usr/bin/python3','--no-build','--no-cache','--index-url','https://pypi.org/simple','--target',str(dest),query],check=True,timeout=100)
  return {str(f.relative_to(dest)):hashlib.sha256(f.read_bytes()).hexdigest() for f in dest.rglob('*') if f.is_file()}
 if kind=='search':link='https://api.github.com/search/repositories?per_page=6&q='+url.quote_plus(query)
 elif kind=='models':link='https://huggingface.co/api/models?limit=15&search='+url.quote_plus(query)
 elif kind=='modelinfo' and re.fullmatch(r'[a-zA-Z0-9._-]+/[a-zA-Z0-9._-]+',query):link='https://huggingface.co/api/models/'+query
 elif kind=='weights' and re.fullmatch(r'[a-zA-Z0-9._-]+/[a-zA-Z0-9._-]+/[a-zA-Z0-9._-]+/[a-zA-Z0-9_./-]+',query):
  org,m,rev,f=query.split('/',3);link='https://huggingface.co/'+org+'/'+m+'/resolve/'+rev+'/'+f
 elif kind=='read' and re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+/[a-zA-Z0-9_/+.-]+',query):link='https://raw.githubusercontent.com/'+query
 elif kind=='pypi' and re.fullmatch(r'[A-Za-z0-9_.-]+',query):link='https://pypi.org/pypi/'+query+'/json'
 else:raise ValueError('source')
 with u.urlopen(link,timeout=20) as r: b=r.read(64000001)
 if len(b)>64000000:raise ValueError('size')
 if kind=='models':return [v['id'] for v in json.loads(b)]
 if kind=='modelinfo':return [v['rfilename'] for v in json.loads(b)['siblings']][:200]
 if kind=='search':return [[x['full_name'],x['default_branch'],x['description']] for x in json.loads(b)['items']]
 if kind=='pypi':
  i=json.loads(b)['info'];return [i['name'],i['version'],i['summary']]
 if b.startswith(b'version https://git-lfs.github.com'):raise ValueError('unresolved LFS')
 dest.mkdir(exist_ok=True)
 (dest/query.split('/')[-1]).write_bytes(b)
 return [len(b),hashlib.sha256(b).hexdigest()]
if __name__=='__main__':
 with tempfile.TemporaryDirectory() as w:
  d=Path(w)
  for k,q in [('wheel','six'),('read','../'),('wheel','-r requirements')]:
   try:fetch(q!='six',k,q,d);raise AssertionError
   except (PermissionError,ValueError):pass
  print('denied base/traversal/options')
  for k,q in [('pypi','six'),('wheel','six'),('models','unitree'),('search','unitree_rl_gym'),('read','unitreerobotics/unitree_rl_gym/main/README.md')]:
   try: print(k,str(fetch(True,k,q,d))[:150],flush=True)
   except Exception as e:print(k,'FAILED',repr(e))

