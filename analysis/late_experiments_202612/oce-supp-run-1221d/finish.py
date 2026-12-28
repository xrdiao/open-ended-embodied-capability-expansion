"""Post-freeze offline evaluation only. Replays have no Codex sessions."""
from local_device import *
from concurrent.futures import ProcessPoolExecutor
import csv,collections,math
from pathlib import Path
TASK={'B':'system','G':'stairs','P':'panel','S':'sound','V':'valve','T':'repeat'}
rows=list(csv.DictReader(open('DISPATCH.csv',encoding='utf-8-sig')))
def plan():
 for a in rows:
  s=a['ID'];t=TASK[s[0]];base=a['重放程序'] or s
  for k in range(int(a['留出数'])):yield (s,base,t,k+(t in ('panel','stairs')))
def one(job):
 s,base,t,i=job
 dest=P('formal',s,str(i))
 row=dict(id=s,source=base,task=t,case=i,replay=int(base!=s))
 lock=P('frozen',base+'.json')
 if not lock.exists():return dict(row,status='not_submitted')
 folder=P('submitted',base)
 try:
  if dest.exists():raise FileExistsError('unexpected formal directory')
  src=source(folder)
  r=H.evaluate(t,i,src,dest,extra=folder/'extra',prior=prior(folder))
  with (dest/'stderr').open('rb') as f:
   modules=[l.split(b'|')[-1].strip().decode(errors='replace') for l in f if l.startswith(b'import time:')]
  save(dest/'imports.json',modules)
  return dict(row,**{k:r[k] for k in ('status','steps','goal','safe','success','simulation_seconds','seconds','events','visits','recorded','pressed')},prior_import=('prior' in modules),sha256=digest(dest/'solve.py'))
 except Exception:
  dest.mkdir(parents=True,exist_ok=True);(dest/'failure.log').write_text(traceback.format_exc())
  return dict(row,status='evaluation_error')
def table(name,a):
 with open(name+'.csv','w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,list(dict.fromkeys(k for v in a for k in v)))
  w.writeheader();w.writerows(a)
def cost(s):
 ch=P('runner/channels',s);f=P('frozen',s+'.json');d=P('scratch',s)
 closed=read(D/(s+'.closed.json'))
 status=closed['classification'];start=D/(s+'.start.json')
 if not start.is_file():return dict(id=s,status=status)
 launch=read(start)['launched']
 meta=read(f) if f.exists() else {}
 end=meta.get('at',closed['closed']);usage={};settings={}
 if (ch/'native.jsonl').exists():
  for l in open(ch/'native.jsonl'):
   try:a=json.loads(l)
   except ValueError:continue
   if a.get('type')=='thread':settings=a['settings']
   if a.get('type')=='thread/tokenUsage/updated':usage=(a['params'].get('tokenUsage') or {}).get('total',{})
 return dict(id=s,status=status,elapsed=round(end-launch,3),practice=len(list(d.glob('attempt-*.json'))),tokens=usage.get('totalTokens'),input_tokens=usage.get('inputTokens'),output_tokens=usage.get('outputTokens'),resource_calls=len(list(d.glob('resource-*.json'))),resource_success=sum(bool(read(f).get('success')) for f in d.glob('resource-*.json')),web_search_calls=sum('"type": "webSearch"' in line for line in open(ch/'native.jsonl')) if (ch/'native.jsonl').exists() else 0,settings=settings,review_note=meta.get('notes',''),hash=meta.get('sha256',{}).get('solve.py'))
def capture(row):
 task,i,s=row['task'],row['case'],row['id']
 path=P('formal',s,str(i));m=read(path/'metadata.json')
 with tempfile.TemporaryDirectory() as tmp:
  c,z,init=H.setup(task,i,P(tmp))
  q=H.np.load(path/'trajectory.npy')
  cam=H.mj.MjvCamera();H.mj.mjv_defaultCamera(cam);cam.azimuth=117;cam.elevation=-24;cam.distance=1.65 if task=='panel' else 4.4
  p=subprocess.Popen(['ffmpeg','-loglevel','error','-nostdin','-f','rawvideo','-pix_fmt','rgb24','-s','640x360','-r','5','-i','-','-threads','2','-pix_fmt','yuv420p',str(path/'simulation.mp4')],stdin=subprocess.PIPE)
  try:
   with H.mj.Renderer(z.m,360,640) as renderer:
    for n in sorted(set(range(0,len(q),10))|{len(q)-1}):
     z.d.qpos[:]=q[n];H.mj.mj_forward(z.m,z.d)
     cam.lookat[:]=[.32,0,.35] if task=='panel' else [z.d.qpos[0]+.65,z.d.qpos[1],.55]
     renderer.update_scene(z.d,camera=cam);pixels=renderer.render()
     p.stdin.write(pixels.tobytes())
     if n==len(q)-1:H.Image.fromarray(pixels).save(path/'last.png')
  finally:p.stdin.close();rc=p.wait()
  if rc:raise ValueError('video')
def check(row):
 t,i,s=row['task'],row['case'],row['id'];root=P('formal',s,str(i))
 r=read(root/'result.json');d=read(root/'metadata.json')['expected'];q=H.np.load(root/'trajectory.npy')
 assert digest(root/'solve.py')==read(P('frozen',row['source']+'.json'))['sha256']['solve.py']
 assert len(q)==r['steps']+1 and len(q)<=H.limits(t)['steps']+1
 v=q[-51:,:3];parked=len(v)==51 and H.np.ptp(v,axis=0).max()<.14
 if t in ('system','valve','repeat'):
  seen=[];cnt={1:0,-1:0}
  for xy in q[:,:2]:
   for j in [-1,1]:
    cnt[j]=cnt[j]+1 if math.dist(xy,[6.45,.88*j])<=.32 else 0
    if cnt[j]==13 and (not seen or seen[-1]!=j):seen.append(j)
  assert seen==r['visits']
  j=d['side'];want=[j]+([-j] if t=='repeat' and d['temp'][str(j)]>=70 else [])
  ok=seen==want and r['reported'].get('tag')==d['tag'] and r['reported'].get('readings')==[d['temp'][str(k)] for k in want] and parked and max(math.dist(x,[6.45,.88*want[-1]]) for x in v[:,:2])<=.32
 elif t=='stairs':ok=parked and min(v[:,0])>=3.4 and max(abs(v[:,1]))<=.75 and min(v[:,2])>=read('private/stairs.json')[i][-1][1]+.6
 elif t=='sound':ok=parked and r['recorded'] and r['reported'].get('label')==d['sound']['label'] and max(math.dist(x,[1.35,0]) for x in v[:,:2])<=.32
 else:
  with tempfile.TemporaryDirectory() as tmp:
   _,z,_=H.setup(t,i,P(tmp));z.d.qpos[:]=q[-1];H.mj.mj_forward(z.m,z.d)
   ok=r['pressed']==[d['index']] and max(q[-1,9:])<.003 and z.d.body('hand').xpos[2]>.24
 assert bool(ok and r['status']=='done' and not r['events'])==r['success']
def main():
 cfg=read(P('SEATS.json'))['seats']
 assert (D/'DEVELOPMENT_COMPLETE.json').exists() and all((D/(s+'.closed.json')).exists() for s in cfg)
 costs=[cost(s) for s in cfg]
 table('development',costs)
 for s in cfg:
  lock=P('frozen',s+'.json')
  if lock.exists():assert hashdir(P('submitted',s))==read(lock)['sha256']
 jobs=list(plan());assert len(jobs)==536
 with ProcessPoolExecutor(3) as pool:results=list(pool.map(one,jobs))
 save(P('results.json'),results)
 issues=[];groups=collections.defaultdict(list)
 for row in results:
  groups[row['id']].append(row)
  if 'success' in row:
   try:check(row);row['review']='ok'
   except Exception:row['review']='discrepancy';issues.append([row['id'],row['case'],traceback.format_exc()])
 table('executions',results)
 notes=['# OCE 补充仿真汇总','',f"本批计划开发 36 个会话，交付 {sum('hash' in c and bool(c['hash']) for c in costs)} 份程序。6 组重放不增加开发样本。",'','|编号|来源|有结果/计划|任务达标|任务和安全均达标|复核一致|','|---|---|---|---|---|---|']
 clips=[]
 for s,g in groups.items():
  done=[r for r in g if 'success'in r]
  notes.append('|%s|%s|%s/%s|%s|%s|%s|'%(s,g[0]['source'],len(done),len(g),sum(r['goal'] for r in done),sum(r['success'] for r in done),sum(r.get('review')=='ok' for r in done)))
  for ok in (True,False):
   sample=next((r for r in done if r['success']==ok),None)
   if sample:
    try:capture(sample);clips.append((s,sample['case']))
    except Exception:issues.append([s,'capture',traceback.format_exc()])
 notes+=['','## 分组计数','','|组|开发或重放单元|有执行记录的单元|全部工况通过的单元|有结果的工况|任务与安全均通过的工况|','|---|---|---|---|---|---|']
 for p in ('BB','BA','BH','GB','GA','GH','PB','PA','PH','VF','VY','VN','TF','TY','TN'):
  g=[groups[p+str(i)] for i in (1,2,3) if p+str(i) in groups]
  rr=[r for a in g for r in a if 'success' in r]
  notes.append('|%s|%s|%s|%s|%s|%s|'%(p,len(g),sum(any('success'in r for r in v) for v in g),sum(all(r.get('success') for r in v) for v in g),len(rr),sum(r['success'] for r in rr)))
 notes+=['','B/G/P/V/T 依次对应系统巡检、上楼、面板、阀门巡检和复检。本表只含新批次，原离线 BB1、BB2、GB1 另计。第二位 B/A/H 为离线、鼓励联网自主选型、额外给线索，F/Y/N 为冻结重放、继承、从零。每组末位 1 至 3 为开发序号。每条继承链共享前序。','同程序多次执行仅衡量指定工况覆盖。资源请求、导入和程序贡献须分别核实。复核从冻结哈希、轨迹及原始设备事件重算判定，不独立重建每一步接触。','未交付、设施问题和任务失败见 development.csv 与 executions.csv，缺失不计为物理失败。',f'复核差异或视频异常共 {len(issues)} 项，见 review.json。']
 save(P('review.json'),dict(issues=issues,clips=clips))
 P('SUMMARY.md').write_text('\n'.join(notes)+'\n')
 with open('evidence.sha256','w') as f:
  for name in ['development.csv','executions.csv','results.json','review.json','SUMMARY.md','formal','evidence','frozen','submitted','runner/dispatch']:
   p=P(name)
   for file in sorted(p.rglob('*')) if p.is_dir() else [p]:
    if file.is_file() and file.name!='background.json':print(digest(file),str(file),file=f)
 print('FINAL',len(results),len(issues))
if __name__=='__main__':main()

