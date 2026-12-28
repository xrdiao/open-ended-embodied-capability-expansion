"""Only assemble isolated developer inputs. This module starts no process, model or queue."""
from pathlib import Path as P
import json,shutil,hashlib,sys,os
ROOT=P(__file__).resolve().parents[1]
RULE='建议上网搜索、利用公开资料和技术成果。请只使用截至{date}（UTC）已经公开的内容。'
OFFLINE='请离线完成，不要联网。'
DATES={'early':'2024 年 12 月 31 日','mid':'2026 年 3 月 31 日','now':'2026 年 12 月 22 日'}
GOALS={'dance':'请让这台仿真 G1 跟随给定的参考动作完成整段舞蹈，结束后站稳。','box':'请让这台仿真 G1 把地上的箱子抱起，搬到前方标记区，放稳后松开双手。'}
def profile(group,task):
 online=group!='offline'
 return dict(goal=GOALS[task],rule=RULE.format(date=DATES[group]) if online else OFFLINE,online=online,web_search='live' if online else 'disabled',shell='native' if online else 'isolated',model='gpt-6.2-sol',reasoningEffort='high',serviceTier='default',practice=30,seconds=3600,episode_limit={'dance':20,'box':45}[task],device=task,QA_CELL='contact1')
def provision(dst,group,task):
 p=P(dst);p.mkdir(parents=True)
 d=profile(group,task)
 for f in ['g1.py','DEVICE.md']+(['reference.npz'] if task=='dance' else ['target.json']):shutil.copyfile(ROOT/'public'/f,p/f)
 (p/'TASK.txt').write_text(d['goal']+'\n'+d['rule']+'\n')
 return d
if __name__=='__main__':
 import tempfile
 from collections import defaultdict
 with tempfile.TemporaryDirectory() as td:
  plans={}
  for task in GOALS:
   fingerprints=[]
   for group in ['offline',*DATES]:
    p=P(td)/task/group;d=provision(p,group,task)
    fingerprints.append({f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in p.iterdir() if f.name!='TASK.txt'})
    assert not {'resources','AGENTS.md','run.py','world.xml','qa','private'} & set(fingerprints[-1])
    plans[task+'-'+group]=d
   assert len(set(str(sorted(z.items())) for z in fingerprints))==1
 (ROOT/'private/plans.json').write_text(json.dumps(plans,ensure_ascii=False,indent=2))
 print('eight input profiles checked; no sessions')
