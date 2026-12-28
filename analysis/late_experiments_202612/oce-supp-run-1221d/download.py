"""Public artifact transfer for the development device. Native tools remain available."""
import os, tempfile, subprocess, json, re, time, hashlib, shutil, urllib.parse, socket, ipaddress
from pathlib import Path as P
PROXY='http://127.0.0.1:7897'
def digest(f):
 h=hashlib.sha256()
 with f.open('rb') as src:
  for block in iter(lambda:src.read(1048576),b''):h.update(block)
 return h.hexdigest()
def variants(spec):
 if spec.startswith('wheel '):
  pkg=spec[6:].strip()
  if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_\.\-]*(?:==[a-zA-Z0-9_.+-]+)?',pkg):raise ValueError('wheel package or wheel package==version')
  url='https://pypi.org/simple'
  return pkg,[('direct',url),('mirror','https://pypi.tuna.tsinghua.edu.cn/simple'),('proxy',url)]
 u=urllib.parse.urlsplit(spec)
 if u.scheme!='https' or u.username or u.password or not u.hostname or u.port not in (443,None):raise ValueError('Expected public HTTPS URL')
 if u.hostname in ('localhost','localhost.localdomain') or '.' not in u.hostname or u.hostname.endswith(('.local','.internal')):raise ValueError('public host only')
 try:addresses=socket.getaddrinfo(u.hostname,443,type=socket.SOCK_STREAM)
 except OSError:addresses=[]
 if any(not ipaddress.ip_address(a[4][0]).is_global for a in addresses):raise ValueError('public host only')
 routes=[('direct',spec)]
 parts=u.path.strip('/').split('/')
 if u.hostname=='raw.githubusercontent.com' and len(parts)>=4:
  org,repo,ref=parts[:3]
  routes.append(('mirror','https://cdn.jsdelivr.net/gh/'+org+'/'+repo+'@'+ref+'/'+('/'.join(parts[3:]))))
 elif u.hostname=='huggingface.co':routes.append(('mirror','https://hf-mirror.com'+u.path))
 elif u.hostname=='files.pythonhosted.org' and u.path.startswith('/packages/'):routes.append(('mirror','https://pypi.tuna.tsinghua.edu.cn'+u.path))
 routes.append(('proxy',spec))
 return None,routes
def attempt(pkg,route,url,out,ttl):
 a=['/usr/bin/bwrap','--die-with-parent','--unshare-all','--share-net','--clearenv','--new-session','--proc','/proc','--dev','/dev','--tmpfs','/tmp','--bind',str(out.resolve()),'/out','--chdir','/out']
 for p in ['/usr','/bin','/lib','/lib64','/etc/ssl','/etc/resolv.conf','/etc/hosts','/etc/nsswitch.conf','/etc/ld.so.cache']:
  a+=['--ro-bind',p,p]
 a+=['--ro-bind',str(P.home()/'.local/bin/uv'),'/uv','--setenv','HOME','/tmp','--setenv','PATH','/usr/bin:/bin','--setenv','UV_HTTP_RETRIES','0','--setenv','UV_HTTP_TIMEOUT',str(min(ttl,40))]
 if route=='proxy':
  for k in ['http_proxy','https_proxy','HTTP_PROXY','HTTPS_PROXY']:a+=['--setenv',k,PROXY]
 if pkg:
  a+=['/uv','--no-config','pip','install','--python','/usr/bin/python3','--link-mode','copy','--no-build','--no-cache','--index-url',url,'--target','/out',pkg]
 else:a+=['/usr/bin/curl','-q','--fail','--silent','--show-error','--location','--max-redirs','6','--proto','=https','--connect-timeout','10','--speed-limit','256','--speed-time','12','--max-time',str(ttl),'-o','/out/artifact','-w','%{http_code} %{size_download}',url]
 r=subprocess.run(a,capture_output=True,timeout=ttl+3,text=True,errors='replace')
 return r.returncode,(r.stdout+r.stderr)[-800:]
def download(spec,work,extra,log,deadline,run=attempt):
 pkg,routes=variants(spec)
 audit=dict(request=spec,attempts=[])
 log.write_text(json.dumps(audit))
 for route,url in routes:
  ttl=min(140 if pkg else 110,int(deadline-time.time())-4)
  if ttl<1:break
  a=dict(route=route,url=url,at=time.time());audit['attempts'].append(a)
  with tempfile.TemporaryDirectory(dir=log.parent) as tmp:
   out=P(tmp)
   try:
    code,msg=run(pkg,route,url,out,ttl)
    a.update(exit=code,detail=msg,elapsed=time.time()-a['at'])
    if code:continue
    if pkg:
     assert list(out.glob('*.dist-info/METADATA'))
     if any(p.is_symlink() for p in out.rglob('*')):raise ValueError('unsupported link in artifact')
     if not extra.is_dir() or extra.is_symlink():raise ValueError('Missing extra directory')
     # Copy inside a mount namespace with no host workspace visible.
     cp=['/usr/bin/bwrap','--die-with-parent','--unshare-all','--clearenv','--ro-bind','/usr','/usr','--ro-bind','/lib','/lib','--ro-bind','/lib64','/lib64','--ro-bind',str(out.resolve()),'/src','--bind',str(extra.absolute()),'/dst','/usr/bin/cp','-a','/src/.','/dst/']
     subprocess.run(cp,check=True,timeout=60,capture_output=True)
     names=[p.name for p in out.glob('*.dist-info')]
     audit['files']={str(f.relative_to(out)):digest(f) for f in out.rglob('*') if f.is_file()}
     data=dict(installed=names,path='/scene/extra')
    else:
     f=out/'artifact'
     name=re.sub('[^A-Za-z0-9_+.-]','_',urllib.parse.urlsplit(spec).path.split('/')[-1])[:150]
     name='download-'+log.stem+'-'+(name or 'artifact')
     data=dict(file=name,sha256=digest(f),bytes=f.stat().st_size)
     os.replace(f,work/name)
    audit.update(success=route,delivery=data)
    return dict(**data,route=route,attempts=audit['attempts'])
   except Exception as ex:a['error']=str(ex)[:300]
   finally:log.write_text(json.dumps(audit,ensure_ascii=False))
 return dict(error='Transfer failed',attempts=audit['attempts'])

