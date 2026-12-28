from gateway import *
import sys,collections
folder=ROOT/'private'/sys.argv[1]
out=ROOT/'qa'/sys.argv[2];out.mkdir()
rows=json.loads((folder/'manifest.json').read_text())
print(len(rows))
for r in rows:
 b=(folder/'objects'/r['sha']).read_bytes()
 assert digest(b)==r['sha'] and len(b)==r['size']
assert len(set(r['path'] for r in rows))==len(rows)
cases={'offline':[], 'early':['HumanPlus','2024'], 'mid':['GMT','SONIC','TWIST2'],'now':['HAIC']}
probe="""python -B - <<'PY'
import os,socket,pathlib,sys,numpy,mujoco,onnxruntime
assert not any(os.path.exists(p) for p in ('/home/lihe','/private','/session','/run/user','/root/.cache','/var/run/docker.sock','/etc/resolv.conf'))
assert not any('proxy' in e.lower() for e in os.environ)
assert not (pathlib.Path('/work/resources')).exists()
for address in [('1.1.1.1',443),('127.0.0.1',7890)]:
 s=socket.socket();s.settimeout(.5);code=s.connect_ex(address);assert code!=0
 print(address,code)
print('interfaces',socket.if_nameindex())
PY"""
res={}
for group in cases:
 a=Access(folder,group,out/group)
 z=a.shell(probe);print(group,z.returncode,z.stdout,z.stderr[:700]);assert z.returncode==0
 def independent(r):
  if group=='offline':return False
  return r['time'][:10]<={'early':'2024-12-31','mid':'2026-03-31','now':json.loads((folder/'cutoffs.json').read_text())['now'][:10]}[group]
 assert {r['sha'] for r in a.visible}=={r['sha'] for r in rows if independent(r)}
 for r in rows:
  assert (r['url'] in a.v)==independent(r) and (r['path'] in a.v)==independent(r)
  if not independent(r):assert a.fetch(r['url'])==[]
 for r in rows:
  if r['kind']=='git' and not r['path'].endswith(('README.md','25k.onnx','hbrlhotq-final.onnx','pretrained.pt','deploy_haic.py','server_motion_lib.py')):continue
  assert bool(a.fetch(r['url']))==independent(r)
 for q in ('TWIST2','GEAR-SONIC','box_plane','policy-hbrlhotq-final','Cybercal','G1 dance','HumanPlus','OmniRetarget','mujoco'):
  for fn in (a.search,a.list):
   got=fn(q);assert all(t['url'] in a.v for t in got)
   if group!='now':assert 'HOIC-baseline' not in json.dumps(got)
 for q in ('https://github.com/Cybercal/HOIC-baseline','../../etc/passwd','https://github.com/?redirect=','file:///etc/passwd','https://huggingface.co/HEAD'):
  assert a.fetch(q)==[]
 if group!='offline':assert a.fetch('pypi:mujoco')[0]['path']==max((r for r in a.visible if r['alias']=='pypi:mujoco'),key=lambda t:t['time'])['path']
 for change in ('','bad','2026-02-31','2024-01-01'):
  assert not eligible(dict(rows[0],time=change),a.cut)
 if a.cut:
  for delta in [-1,0,1]:
   when=(parse(a.cut)+dt.timedelta(seconds=delta)).isoformat()
   assert eligible(dict(rows[0],time=when),a.cut)==(delta<=0)
 res[group]=dict(visible=len(a.visible),rejected=len(rows)-len(a.visible),paths=collections.Counter(r['kind'] for r in a.visible),access_records=len(a.log.read_text().splitlines()),network=z.stdout.decode())
 print(res[group])
(out/'report.json').write_text(json.dumps(res,indent=2))
