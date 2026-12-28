import csv,json,hashlib
from pathlib import Path as P
from contracts import public_text
from time_policy import limits
tasks={'B':'system','G':'stairs','P':'panel','S':'sound','V':'valve','T':'repeat'}
hint={'B':'IfcOpenShell','G':'Unitree Robotics 的 unitree_rl_lab'}
old=json.loads(P('private/manifest.json').read_text())
seats={};rr=list(csv.DictReader(open('DISPATCH.csv',encoding='utf-8-sig')))
for r in rr:
 s=r['ID'];k,j,_=s
 t=tasks[k];n={'panel':3,'stairs':3,'sound':12}.get(t,4)
 r.update(开发上限分钟=0 if j=='F' else 60,公开场景数=n,练习上限=0 if j=='F' else 30,状态='仅冻结重放' if j=='F' else '按序派发')
 assert int(r['单次仿真秒'])==limits(t)['sim_s']
 if j=='F':continue
 x=old[s]
 assert x['task']==t and x['access']==(j!='B') and x['prior']==r['继承自']
 b=public_text(t,x['access'],hint[k] if j=='H' else None,j=='Y')
 assert b==P('private/briefs',s+'.txt').read_text()
 b+='\n'+"""开发窗口为 60 分钟（含工具调用和练习），可提前提交。最多 30 次仿真练习，公开场景编号 1 至 {n}，允许重复。每次重置计一次。无需用完额度。
唯一设备接口 device，每次 request 用不同的简短英文编号，command 为字符串。
• shell 在隔离的 /work 执行 Bash，目录跨调用保留，可用 heredoc 编写 solve.py。python3 可用，网络关闭。public/各编号目录提供对应输入和 initial.json。禁止访问其他工作区或推测未授权的测试资料。
• robot 的 command 仅填场景编号，将当前 solve.py 在对应公开场景执行一次，返回设备记录及程序诊断。可在程序里用 stderr 输出调试信息。终止前必须显式提交。
• submit 的 command 写简短说明（资源、改动、已知问题），冻结 solve.py 和获准依赖。只有一个 Python 源文件 solve.py 会作为本次新程序交付，公开样例、开发临时文件不随程序部署。
• result 可用原 request 取回回执，所有回执附剩余时间和次数。""".format(n=n)
 if x['access']:b+='\n'+"""开发时可联网搜索公开技术。用 device 的 fetch 操作获取资源，command 填下列形式之一：search 关键词（GitHub 仓库），read 组织/仓库/版本/路径，pypi 包名，wheel 包名或包名==版本，models 关键词，modelinfo 组织/模型，weights 组织/模型/版本/路径。成功获取的轮子和文件放在 /extra 并随程序部署，已加入 Python 搜索路径。不得检索或匹配委托数据原文、录音或评测标签，不得向外发送数据。"""
 if j=='Y':b+='\n前次交付的 prior.py 和依赖已提供。若该程序还依赖更早一版，另提供 ancestor.py。可自行决定如何利用。'
 assert not any(d in b for d in ('OCE','评分','对照','假设','/home/','sysu'))
 d=P('seats')/s;d.mkdir(exist_ok=True);(d/'TASK.txt').write_text(b)
 P('private/briefs',s+'.txt').write_text(b)
 x.update(enabled=True,seconds=3600,practice=30,scenes=n,brief=hashlib.sha256(b.encode()).hexdigest())
 seats[s]=dict(**x,online=x['access'],condition='A0',phase=int(r['阶段']))
assert len(seats)==36 and sum(x['online'] for x in seats.values())==30
for k in ('B','G'):
 for n in '123':
  a=P('seats',k+'A'+n,'TASK.txt').read_text()
  b=P('seats',k+'H'+n,'TASK.txt').read_text()
  assert a==b.replace('可参考的外部资源为 '+hint[k]+'。','')
P('private/manifest.json').write_text(json.dumps(old,indent=2))
P('SEATS.json').write_text(json.dumps(dict(order=list(seats),seats=seats),indent=2))
with open('DISPATCH.csv','w',encoding='utf-8-sig',newline='') as f:
 w=csv.DictWriter(f,list(rr[0]));w.writeheader();w.writerows(rr)
print(len(seats),len(rr),sum(int(r['留出数']) for r in rr))
