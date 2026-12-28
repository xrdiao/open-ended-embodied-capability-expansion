from judge import *
import csv,concurrent.futures
from search_audit import audit
def single(job):
 s,x,case=job
 p=BASE/'formal'/s;target=p/case;w=p/('work-'+case)
 b=dict(id=s,task=x['task'],group=x['group'],rep=x['rep'],scene=case,success=False)
 if not (BASE/'frozen'/(s+'.json')).exists():return dict(b,status='no_delivery')
 try:
  copy(BASE/'submitted'/s,w)
  perform(x['task'],case,w,target,x['episode_limit'])
  b.update(score(target),status='executed')
  save(p/(case+'.json'),b)
  # Retain all generated files. A clean session snapshot remains under submitted/.
  original=read(BASE/'frozen'/(s+'.json'))['sha256']
  changed=inspect_tree(w)
  delta={k:v for k,v in changed.items() if original.get(k)!=v}
  save(p/(case+'-changes.json'),dict(changed=delta,removed=sorted(set(original)-set(changed))))
  for key in delta:
   f=w/key
   if not f.is_symlink() and f.is_file():
    dest=p/('generated-'+case)/key
    dest.parent.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(f,dest)
  if w.parent==p and not w.is_symlink():shutil.rmtree(w)
 except Exception:
  b.update(status='review',success=None)
  (p/(case+'.error')).write_text(traceback.format_exc())
 return b
def output(file,rows):
 with open(file,'w',encoding='utf-8-sig',newline='') as f:
  z=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
  z.writeheader();z.writerows(rows)
def main():
 seats=read(BASE/'SEATS.json')['seats'];run=BASE/'runner';d=run/'dispatch'
 dev=[];jobs=[];issues=[]
 for s,x in seats.items():
  f=BASE/'frozen'/(s+'.json');meta=read(f) if f.exists() else {}
  p=BASE/'formal'/s;p.mkdir()
  folder=run/'channels'/s
  start=read(d/(s+'.start.json'))['launched'];closed=read(d/(s+'.closed.json'))
  rec=dict(id=s,task=x['task'],group=x['group'],rep=x['rep'],classification=closed['classification'],
   elapsed_s=min(3600,meta.get('at',closed['closed'])-start),freeze=meta.get('mode'),
   practice=len(list((BASE/'scratch'/s).glob('practice-*.json'))))
  try:
   audit(folder/'native.jsonl',BASE/'audit')
   a=read(BASE/'audit'/(s+'.json'))
   rec.update(web_events=len(a['web']),result_rows=sum(len(z.get('results') or []) for z in a['web']),shell_candidates=len(a['network_command_candidates']))
   save(BASE/'audit'/(s+'-files.json'),inspect_tree(BASE/'scratch'/s/'work'))
  except Exception:issues.append([s,'audit',traceback.format_exc()])
  if meta and inspect_tree(BASE/'submitted'/s)!=meta['sha256']:raise RuntimeError('integrity '+s)
  dev.append(rec)
  jobs.extend((s,x,'H%d'%i) for i in range(1,9))
 output('development.csv',dev)
 with concurrent.futures.ProcessPoolExecutor(max_workers=2) as pool:
  results=[]
  for r in pool.map(single,jobs):
   results.append(r);print(r['id'],r['scene'],r['status'],r['success'],flush=True)
   if r['status']=='review':issues.append([r['id'],r['scene']])
   with open('formal.jsonl','a') as f:f.write(json.dumps(r,default=lambda v:v.item())+'\n')
 output('executions.csv',results)
 assert len(dev)==24 and len(results)==192
 save(BASE/'results.json',dict(development=dev,formal=results,review=issues))
 return int(bool(issues))
if __name__=='__main__':sys.exit(main())

