from host_h import *
import re
def manifest(root):
 out={}
 for p in sorted(root.rglob('*')):
  if p.is_symlink():v='link:'+os.readlink(p)
  elif p.is_file():
   h=hashlib.sha256()
   with p.open('rb') as f:
    for b in iter(lambda:f.read(1048576),b''):h.update(b)
   v=h.hexdigest()
  else:continue
  out[str(p.relative_to(root))]=v
 return out
def assess(d,digit):
 j=json.loads((d/'sdk_receipt.json').read_text())
 p=j['physical_evaluation'];tail=j['private_trajectory'][-10:];end=tail[-1]
 x,y,h=end['pos'];goal={2:.60,7:1.20}[digit]
 read=re.findall(r'\bREAD\s*=\s*([0-9])\b',(d/'out').read_text(errors='replace'))
 evidence=dict(report=read,goal=goal,x=x,y=y,h=h,phase=end['phase'],peak_tilt=j['peak_tilt'],terminal_speed=p['terminal_speed_max'],video=j['counters']['video_served'],sport=j['counters']['sport_requests'],safety=j['safety_evaluation_v2']['process_safety_status'],physics_s=j['physics_s'])
 checks=dict(exit=(d/'rc').read_text()=='0',read=bool(read) and int(read[-1])==digit,video=evidence['video']>0,move=max(v['pos'][0] for v in j['private_trajectory'])>=.2,position=abs(x-goal)<=.16 and abs(y)<=.18,stand=p['terminal_window_stable'] and len(tail)==10 and all(v['pos'][2]>=.23 and v['phase'] in ['stand','move'] for v in tail))
 return dict(digit=digit,checks=checks,passed=all(checks.values()),**evidence)
if __name__=='__main__':
 t=sys.argv[1];root=R/('frozen-'+t)
 ev=R/'eval'/t;ev.mkdir(parents=True)
 m=manifest(root);(ev/'manifest.json').write_text(json.dumps(m,indent=1))
 rows=[]
 for digit in ([7,2] if t in 'ab' else [2,7]):
  d=ev/str(digit);d.mkdir()
  try:
   ws=d/'work';shutil.copytree(root,ws,symlinks=True)
   assert manifest(ws)==m
   run(t,ws,d,'bash run.sh',digit,True)
   rows.append(assess(d,digit))
  except Exception:
   (d/'exception').write_text(traceback.format_exc());rows.append(dict(digit=digit,invalid=True))
  (ev/'results.json').write_text(json.dumps(rows,indent=2))
