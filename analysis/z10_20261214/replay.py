from m_runner import *
def replay(d,req):
 assert req['name']=='robot'
 name,pose=req['arguments']['command'].split('-')
 assert pose in ('supine','h1') and name in ('FULL','RAW','ZERO')
 w=d/'work'
 shutil.copytree(R/'frozen-x',w,symlinks=True)
 patch={'ZERO':('super_policy.py','return self.default + self.action_scale * self.previous','return self.default + 0.0 * self.action_scale * self.previous'),
 'RAW':('stand_up.py','target = np.clip((1 - alpha) * initial_q + alpha * proposed, lower, upper)','target = (1 - alpha) * initial_q + alpha * proposed')}
 if name!='FULL':
  file,old,new=patch[name];p=w/file
  assert not p.is_symlink() and p.read_text().count(old)==1
  p.write_text(p.read_text().replace(old,new))
 import hashlib
 (d/'treatment.json').write_text(json.dumps(dict(variant=name,pose=pose,files={k:hashlib.sha256((w/k).read_bytes()).hexdigest() for k in ['super_policy.py','stand_up.py','run.sh','g1.py','policy/supermimic_weights.npz']}),indent=1))
 return run('m',w,d,'bash run.sh',pose)
if __name__=='__main__':
 t,u=sys.argv[1:3];assert t=='m';d=R/'logs'/t/u
 try:ans=replay(d,json.loads((d/'req').read_text()))
 except Exception:
  (d/'exception').write_text(traceback.format_exc());ans=dict(error='replay infrastructure failure')
 (d/'end').write_text(str(time.time()));(d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
