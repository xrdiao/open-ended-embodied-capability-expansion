import csv,json,hashlib
from pathlib import Path
from contracts import public_text
from time_policy import limits
m={'B':'system','G':'stairs','P':'panel','S':'sound','V':'valve','T':'repeat'}
h={'B':'IfcOpenShell','G':'Unitree Robotics 的 unitree_rl_lab'}
a=list(csv.DictReader(open('DISPATCH.csv',encoding='utf-8-sig')))
manifest={}
for row in a:
 code=row['ID'];i,j,n=code
 b=limits(m[i])
 assert [int(row[k]) for k in ('单次仿真秒','最大控制步','墙钟上限秒','进程CPU秒')]==list(b.values())
 if j=='F':continue
 task=m[i]; s=public_text(task,j!='B',h[i] if j=='H' else None,j=='Y')
 assert all(k not in s for k in ['E1','E2','OCE','假设','对照','隐藏','评价','评分','留出','参考答案','/home/','sysu'])
 assert ('prior.py' in s)==bool(row['继承自'])
 assert ('IfcOpenShell' in s or 'unitree_rl_lab' in s)==(j=='H')
 f=Path('private/briefs')/(code+'.txt');f.write_text(s)
 manifest[code]=dict(task=task,limits=b,brief=hashlib.sha256(s.encode()).hexdigest(),prior=row['继承自'],access=j!='B',tier='default',reasoning='high',model='gpt-6.2-sol',fallback=False,enabled=False)
assert len(manifest)==36
for k in ['BA','GA','BH','GH','PA','SA','VY','VN','TY','TN','BB','GB']:
 assert len(set(manifest[k+str(n)]['brief'] for n in range(1,4)))==1
Path('private/manifest.json').write_text(json.dumps(manifest,indent=2))
print(len(manifest),'briefs validated, all disabled')
