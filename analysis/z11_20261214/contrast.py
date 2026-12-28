from fork_host import R,Z,E,run
import json,hashlib,shutil,subprocess,traceback,time
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
dest=R/'contrast'
dest.mkdir()
for tag,i in [('a',0),('b',0),('b',1),('a',1)]:
 for cond in (['full','zero'] if i==0 else ['zero','full']):
  d=dest/(tag+str(i)+'-'+cond)
  d.mkdir()
  try:
   w=d/'work'
   shutil.copytree(R/('frozen-'+tag),w,symlinks=True)
   files=json.loads((Z/(tag+'.manifest.json')).read_text())
   assert all(sha(w/k)==h for k,h in files.items())
   f=w/('stand.py' if tag=='a' else 'recovery.py')
   source=f.read_text()
   key=' + self.scale * self.action'
   assert source.count(key)==1
   if cond=='zero':f.write_text(source.replace(key,' + self.scale * (0.0 * self.action)'))
   (d/'change.json').write_text(json.dumps(dict(before=files[f.name],after=sha(f),source=f.name,arm=cond)))
   run(tag,w,d,'bash run.sh',['supine','h1'][i])
   data=json.loads((d/'evaluation.json').read_text())
   data.update(json.loads(subprocess.check_output([str(E/'bin/python'),str(Z/'j_score.py'),str(d)])))
   data.update(rc=int((d/'rc').read_text()),fork=json.loads((d/'fork.json').read_text()))
   assert sha(d/'reset.npz')==sha(R/'eval'/tag/str(i)/'reset.npz')
   (d/'result.json').write_text(json.dumps(data,indent=1))
   print(d.name,data['standing_span_s'],data['rc'],data['fork'],flush=True)
  except Exception:
   (d/'fault').write_text(traceback.format_exc())
   print(d.name,'fault',flush=True)
(dest/'done').write_text(str(time.time()))
