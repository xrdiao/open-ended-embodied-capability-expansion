from pathlib import Path
import os
z=Path(__file__).resolve().parent
prev=z.parent/'z12_20261215'
R=z.parents[2]/'oce-z13-20261215'
tags=[a+str(i) for i in range(1,6) for a in 'abcd']+['x0','y0']
for t in tags:
 p=R/('device-'+t);p.mkdir(exist_ok=True)
 if not (p/'device').exists():(p/'device').symlink_to(z/'device.py')
def src(name):return (prev/name).read_text().replace('oce-z12','oce-z13')
g=src('g1_host.py')
g=g.replace("161+['n1','n2','s1','s2','w1','w2','p1','p2','f0','f1'].index(tag)","130+"+repr(tags)+".index(tag)").replace("tag[0] in 'spf'","tag[0] in 'dx'").replace("is_t=tag in 'tun'","is_t=False")
g=g.replace("    p=sp.Popen(a+","""    limit=90 if case else 150
    if d.parent.parent==R/'logs':
     limit=min(limit,float((d.parent/'deadline').read_text())-time.time()-0.15)
    if limit<=0:return dict(rc=124,error='budget elapsed')
    p=sp.Popen(a+""").replace("p.wait(timeout=90 if case else 150)","p.wait(timeout=limit)")
g=g.replace("[.93,1.72] if tag in 'tun' else ['supine','h1']","['supine','h1']")
g=g[:g.index('def handle(')]+'''def handle(t,d,req):
 from closeout import freeze
 w=R/'ws'/t;w.mkdir(exist_ok=True)
 if req['name']=='submit':return freeze(t,'manual',d)
 return run(t,w,d,req['arguments']['command'],'supine' if req['name']=='robot' else None)
'''
(z/'g1_host.py').write_text(g)
h=src('host.py')
h=h[:h.index('assert t in')]+f'assert t in {tags!r}\nfrom g1_host import handle,judge\n'+h[h.index("d=R/'logs'"):]
h=h.replace("t[0] in 'nscf'","(t[0] in 'adx' or mode=='judge')").replace('try:ans=handle(t,d,json.loads((d/\'req\').read_text()))',"""from closeout import lock,checktime
try:
 with lock(t):
  if (R/('frozen-'+t)).exists():ans=dict(error='already closed')
  elif time.time()>=checktime(t) and not (json.loads((d/'req').read_text())['name']=='submit' and float((d/'start').read_text())<checktime(t)):ans=dict(error='budget elapsed')
  else:ans=handle(t,d,json.loads((d/'req').read_text()))
  ans.update(slot=t,request=d.name,remaining_s=max(0,int(checktime(t)-time.time())))""")
(z/'host.py').write_text(h)
s=src('device.py')
s=s.replace("[x+y for x in 'nswpcd' for y in '12']",repr(tags))
s=s.replace("def reply():","""def reply():""")
s=s[:s.index('now=time.time()')]+'''from closeout import lock,checktime
with lock(t):
 now=time.time()
 started=L/'started'
 if not started.exists():
  started.write_text(str(now))
  (L/'deadline').write_text(str(now+(35 if t in ['x0','y0'] else 3300)))
  with (L/'close.log').open('w') as f:
   sp.Popen([sys.executable,'-B',str(Z/'closeout.py'),t],stdin=sp.DEVNULL,stdout=f,stderr=sp.STDOUT,cwd=Z,start_new_session=True)
 if now>=checktime(t):sys.exit('closed: time budget expired')
 if (R/('frozen-'+t)).exists():sys.exit('closed: submitted')
 for p in L.iterdir():
  if p.is_dir() and not (p/'res').exists():sys.exit('wait for id '+p.name+' with result')
 d.mkdir()
 (d/'req').write_text(json.dumps(dict(name=op,arguments=dict(command=cmd)),ensure_ascii=False))
 (d/'start').write_text(str(now))
 with (d/'log').open('w') as f:
  sp.Popen(['/usr/bin/python3','-B',str(Z/'host.py'),t,u],cwd=Z,stdin=sp.DEVNULL,stdout=f,stderr=sp.STDOUT,start_new_session=True)
reply()
'''
(z/'device.py').write_text(s)
(z/'device.py').chmod(0o700)
