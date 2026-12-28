"""Discover authorized public descriptors without importing skill code."""
from pathlib import Path
import json,re
from .cap_plan import DependencyPlan
from cap_contract import check_fields,entry_availability,entry_file

ALIASES={'区域':'region goal navigation localization mapping planning','导航':'navigation path planning locomotion pose map','定位':'odometry localization pose lidar','地形':'terrain elevation mapping','建图':'map mapping elevation','规划':'path planning route','步态':'locomotion gait control','避障':'obstacle footprint planning','目标':'goal navigation','圆形':'region','读数':'reading perception','感知':'perception observation rgbd lidar','足式':'legged quadruped locomotion','地图':'map mapping'}
def tokens(text):
    text=str(text).lower()
    for k,v in ALIASES.items():
        if k in text:text+=' '+v
    return set(re.findall(r'[a-z0-9]+|[\u4e00-\u9fff]+',text))
def supplied_types(workspace):
    try:
        card = json.loads((Path(workspace)/'interface.json').read_text())
    except (FileNotFoundError,json.JSONDecodeError):
        return []
    supplied = card.get('capability_inputs', []) if isinstance(card, dict) else []
    if not isinstance(supplied,list) or any(not isinstance(t,str) for t in supplied):
        raise ValueError('interface capability_inputs must list type names')
    return supplied


class Registry:
    def __init__(self,roots):self.roots=tuple(dict.fromkeys(Path(x).resolve() for x in roots))
    def records(self):
        seen={}
        for root in self.roots:
            for d in sorted(root.iterdir()):
                if not d.is_dir() or not d.resolve().is_relative_to(root):continue
                desc=d/'SKILL.md';p=d/'CAPABILITY.json'
                if not desc.is_file() and not p.is_file():continue
                if not desc.resolve().is_relative_to(d.resolve()) or not p.resolve().is_relative_to(d.resolve()):continue
                if d.name in seen:raise ValueError('ambiguous capability name '+d.name)
                description=''
                if desc.is_file():
                    for line in desc.read_text().splitlines()[:12]:
                        if line.startswith('description:'):description=line.split(':',1)[1].strip();break
                error=None
                try:card=json.loads(p.read_text()) if p.is_file() else {}
                except (ValueError,OSError):card={};error="malformed card"
                if not isinstance(card,dict):card={};error="malformed card"
                try:
                    check_fields(card)
                    if 'entry' in card:entry_file(d,card)
                    adm,reason=entry_availability(d,card)
                except (ValueError,TypeError,KeyError) as ex:adm,reason,error='described',str(ex),str(ex)
                sig=card.get('signature')
                row={'name':d.name,'description':description,'provides':card.get('provides',[]),'requires':card.get('requires',[]),'entry':card.get('entry'),'signature':sig,'entry_status':adm,'entry_reason':reason,'validated_levels':sorted({x['level'] for x in card.get('validated',[])}),'unified':bool(card.get('entry') and sig and not error)}
                if row['unified']:
                    suffix=''
                    if sig.get('api')==2:
                        operation='open' if sig.get('mode')=='stream' else 'call'
                        timeout=', timeout_s=<seconds>' if sig['motion'] else ''
                        row['example']=f"ctx.{operation}({d.name!r}, goal, inputs={{...}}, params={{...}}{timeout}{suffix})"
                    else:
                        args=', '.join(k+'=<'+v+'>' for k,v in sig['inputs'].items() if k!='goal')
                        row['example']='ctx.call('+repr(d.name)+', goal'+(', '+args if args else '')+suffix+')'
                else:row['example']='Read '+d.name+'/SKILL.md; no unified entry yet'
                seen[d.name]=(d,card,row)
        return seen
    def get(self,name):return self.records()[name]
    def plan(self,target,*,supplied=()):
        return DependencyPlan((r for _,_,r in self.records().values()),supplied).plan(target)

    def search(self,need,*,input_types=(),output_type=None,k=5,callable_only=False,supplied=()):
        if not 1<=int(k)<=30:raise ValueError('k must be 1..30')
        q=tokens(need);out=[]
        records=list(self.records().values())
        for _,_,r in records:
            if callable_only and r['entry_status']!='callable':continue
            s=r['signature'] or {};ins=set(s.get('inputs',{}).values())|set(s.get('optional',{}).values())|{s.get('goal'),s.get('observation')}
            if input_types and not set(input_types)<=ins:continue
            if output_type and s.get('output')!=output_type:continue
            text=' '.join([r['name'],r['description'],*r['provides'],*r['requires'],*s.get('keywords',[])])
            t=tokens(text);score=len(q&t)*3+len(q&tokens(r['name']))*2
            if input_types or output_type:score+=12
            if not score:continue
            score+=2*(r['entry_status']=='callable')+int(r['unified'])
            out.append((score,r))
        rows=[dict(r,score=score) for score,r in sorted(out,key=lambda x:(-x[0],x[1]['name']))[:int(k)]]
        return DependencyPlan((r for _,_,r in records),supplied).annotate(rows)
