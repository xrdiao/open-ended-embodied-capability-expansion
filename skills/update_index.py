"""Generate the single live capability catalogue without importing skills."""
from pathlib import Path
import ast
import json
import os
import tempfile

ROOT=Path(__file__).resolve().parent

def clean(s):
    return str(s).replace('|','／').replace('\n',' ').strip()

def explicit_main(path):
    """A conventional CLI hint, not a claim of executable readiness."""
    if path.suffix=='.sh':
        return True
    try:
        tree=ast.parse(path.read_text())
    except (OSError, UnicodeError, SyntaxError):
        return False
    for n in tree.body:
        if not isinstance(n,ast.If) or not isinstance(n.test,ast.Compare):
            continue
        t=n.test
        if len(t.ops)==1 and isinstance(t.ops[0],ast.Eq):
            a,b=t.left,t.comparators[0]
            if any(isinstance(x,ast.Name) and x.id=='__name__' and
                   isinstance(y,ast.Constant) and y.value=='__main__'
                   for x,y in ((a,b),(b,a))):
                return True
    return False

def render(root=None):
    root=Path(root or ROOT)
    groups={'通用能力与工具':[],'Panda 与机械臂':[],'G1 人形':[],'Go2 与其他四足':[],'通用感知、建图与规划':[]}
    for p in sorted(root.iterdir()):
        doc=p/'SKILL.md'
        if not p.is_dir() or not doc.is_file():
            continue
        lines=doc.read_text(errors='replace').splitlines()
        description=next((l.split(':',1)[1].strip() for l in lines[:15] if l.startswith('description:')),p.name)
        card={}
        if (p/'CAPABILITY.json').is_file():
            try:
                value=json.loads((p/'CAPABILITY.json').read_text())
                if isinstance(value,dict):
                    card=value
            except (OSError,ValueError):
                pass
        provides=[str(x) for x in card.get('provides',[]) if isinstance(x,str)]
        if provides:
            description+='；声明输出/能力：'+ '、'.join(provides[:3]) + (' 等，详见声明' if len(provides)>3 else '')
        entry=card.get('entry')
        direct=[x for x in sorted(p.iterdir()) if x.is_file() and x.suffix in ('.py','.sh') and not x.name.startswith('test_')]
        cli=[x.name for x in direct if explicit_main(x)]
        modules=[x.name for x in direct if x.name not in cli]
        parts=[]
        if entry:
            sig=card.get('signature') or {}
            mode=sig.get('mode','call')
            parts.append(f'声明统一入口 {entry}（{mode}）')
        if cli:
            parts.append('脚本入口候选：'+', '.join(cli))
        if modules:
            parts.append('库模块：'+', '.join(modules))
        usage='；'.join(parts) or '方法或说明；详见 Skill'
        levels=sorted({str(x.get('level','')) for x in card.get('validated',[]) if isinstance(x,dict) and x.get('level')})
        validation='、'.join(levels) if levels else ('详见包内验证记录及适用范围' if (p/'VALIDATION.md').exists() else '详见 Skill 声明；无统一验证等级')
        if p.name.startswith('panda-') or p.name in ('robot-held-object-guard','observed-support-arm-path'):g='Panda 与机械臂'
        elif p.name.startswith('g1-'):g='G1 人形'
        elif p.name.startswith(('go2-','anymal-')):g='Go2 与其他四足'
        elif p.name in ('robot-skill-runtime','robot-task-harness','autonomous-robot-task-execution','capability-acquisition'):g='通用能力与工具'
        else:g='通用感知、建图与规划'
        groups[g].append(f'| [{p.name}]({p.name}/SKILL.md) | {clean(description)} | {clean(usage)} | {clean(validation)} |')
    out=['# 公共能力功能目录','',f'当前包含 {sum(map(len,groups.values()))} 个能力与通用工具包。此文件从同一个共享库的实际声明和文件生成；各包 SKILL.md 为使用说明。入口候选只表示发现了脚本或声明，不保证可运行、闭环或物理成功。验证等级和适用边界以包内证据为准。','',
         '刷新功能目录：`python -B skills/update_index.py` 或 `cap catalog`。','']
    for g,rows in groups.items():
        if rows:
            out+=['## '+g,'','| 功能包 | 实际功能与声明能力 | 执行入口与模块 | 验证信息 |','| --- | --- | --- | --- |',*rows,'']
    return '\n'.join(out)+'\n'

if __name__=='__main__':
    target=ROOT/'CAPABILITY_INDEX.md';data=render()
    with tempfile.NamedTemporaryFile(dir=ROOT,mode='w',encoding='utf-8',prefix='.index-',delete=False) as f:
        f.write(data);tmp=Path(f.name)
    tmp.chmod(0o644);os.replace(tmp,target)
    print(target)
