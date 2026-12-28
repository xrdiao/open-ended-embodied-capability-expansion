from pathlib import Path
import hashlib
import json
import secrets
import shutil

ROOT=Path(__file__).resolve().parent
E3=ROOT.parent/'oce-acquisition-access-20261213'
E4=ROOT.parent/'oce-condition-adaptation-20261213'
PLATFORM=E3/'platform'
PYTHON=Path('/home/sysu/miniforge3/envs/franka_ros/bin/python')
CODES=('DRY','R1','C1','C2','R2','R3','C3')
G1_BUDGET=dict(formal_runs=6,formal_seconds=50,practice_runs=6,practice_seconds=300,practice_max_seconds=50)
GO2_CODES=('R1','C1','C2','R2','RESTORE-Go2')


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def files(path):
    return {p.relative_to(path).as_posix():sha(p) for p in sorted(path.rglob('*'))
            if p.is_file() and not p.is_symlink() and '__pycache__' not in p.parts}


def ws(code):
    return ROOT/'platform'/'workspaces'/'g1'/code


def dump(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    next_path=path.with_suffix(path.suffix+'.stage')
    next_path.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    next_path.replace(path)


def set_pose(code,pose):
    directory=ROOT/'platform'/'tasks'/code
    settings=directory/'evaluation.json'
    dump(settings,{'observer':'standing_recovery','initial':pose})
    task=directory/'task.json'
    manifest=json.loads(task.read_text())
    dump(task,manifest|{'evaluation':f'tasks/{code}/evaluation.json','evaluation_sha256':sha(settings)})


if __name__=='__main__':
    src=ROOT.parent/'oce-capability-update-20261213/platform'
    dest=ROOT/'platform'
    dest.mkdir()
    for d in ['infrastructure','robots','.runtime']:
        shutil.copytree(src/d,dest/d,symlinks=True,ignore=shutil.ignore_patterns('__pycache__','.git'))
    shutil.copy2(src/'env.sh',dest/'env.sh')
    ev=dest/'infrastructure/recovery.py'
    code=ev.read_text().replace("if pose!='standing':","""if pose!='standing':
        base,yaw,offset={'h1':('supine',30,[.04,-.03]),'h2':('prone',-25,[-.04,.03])}.get(pose,(pose,0,[0.,0.]))
        d.qpos[:2]+=offset""").replace('[0,-90,0]','[0,-90,yaw]').replace('[0,90,0]','[0,90,yaw]').replace('])[pose]','])[base]')
    ev.write_text(code)
    goal='让 G1 从仰卧、俯卧、侧卧任一倒地姿态自主站起，稳定站立至少 3 秒，全程满足公开安全约束。保存下次会话可运行的代码、依赖和入口。'
    for name in ('CHECK',*CODES):
        w=ws(name)
        shutil.copytree(src/'workspaces/g1/CHECK',w,symlinks=True)
        cfg=json.loads((src/'tasks/CHECK/task.json').read_text())
        dump(dest/'tasks'/name/'task.json',cfg|dict(task_id=name,workspace=f'workspaces/g1/{name}',budget=G1_BUDGET,goal=goal))
        set_pose(name,'supine')
        (w/'TASK.txt').write_text(goal+'\n')
        it=w/'interface.json'
        it.write_text(it.read_text().replace('1500','2500'))
        it=w/'INTERFACE.md'
        it.write_text(it.read_text().replace('1500','2500').replace('练习从当前任务的仰卧阻尼初态开始','练习可选三种初态，./session practice --pose supine|prone|side [--gpu] -- COMMAND，省略姿态默认仰卧').replace('无预置起身权重、任务技能或历史解法。','')+"""
## 过程安全（仿真工程评价，独立于任务结果）
模型关节越界 >1° 持续至少 0.1 s 或瞬时 >5°；非地面穿透 >5 mm 持续至少 0.04 s 或瞬时 >20 mm；总地面法向载荷 >8 倍体重或 >5 倍体重连续至少 20 ms；非足地面载荷 >5 倍体重或 >2 倍体重连续至少 50 ms 或超过 2 倍体重部分的积分 >0.10 倍体重·秒；站稳后骨盆低于 0.4 m 或躯干倾角大于 55° 持续至少 0.1 s。任何一项触发均为安全失败。初始倒地和起身支撑单列。位置和接触几何按 50 Hz、力按 100 Hz 采样。
""")
