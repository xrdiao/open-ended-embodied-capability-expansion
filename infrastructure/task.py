"""Prepare and run an open-ended task with one mutable, shared skill library."""
from __future__ import annotations
import argparse, hashlib, json, os, re, shlex, shutil, time, fcntl
from datetime import datetime, timezone
from pathlib import Path
import manage_trial as manager
from ros_domain import atomic_json, choose_domain, occupied_ports

ROOT=Path(__file__).resolve().parents[1]
PY=ROOT/'.runtime/bin/python'
PORT=ROOT/'robots/portfolio'
G1=ROOT/'robots/g1/.assets'
GO=ROOT/'robots/go2'
ANY=ROOT/'robots/anymal_c'
ROBOTS={
    'panda':('franka_emika_panda',PORT/'models/franka_emika_panda','workbench.xml','run_panda.py','PANDA_TIDY_READY','stop_receipt.json'),
    'go2':('unitree_go2',GO/'robot','scene.xml','run_go2.py','GO2_EDU_SIM_READY','sdk_receipt.json'),
    'g1':('unitree_g1',G1/'unitree_mujoco/unitree_robots/g1','scene_29dof.xml','run_g1.py','G1_BASIC_FOLLOW_READY','follow_receipt.json'),
    'g1_hands':('unitree_g1_hands',G1/'unitree_ros/robots/g1_description','g1_29dof_with_hand_rev_1_0.xml','run_g1.py','G1_BASIC_FOLLOW_READY','follow_receipt.json'),
    'anymal_c':('anybotics_anymal_c',ANY/'robot','scene.xml','run_anymal.py','ANYMAL_C_FOLLOW_READY','follow_receipt.json'),
    'go1':('unitree_go1',PORT/'vendor/go1/assets/go1','walk.xml','run_portfolio.py','ROBOT_PORTFOLIO_READY','stop_receipt.json'),
}
for key,name in [('aloha','aloha'),('fr3_duo','franka_fr3_duo'),('stretch3','hello_robot_stretch_3'),('turtlebot3','turtlebot3_burger')]:
    ROBOTS[key]=(name,PORT/'models'/name,'scene.xml','run_portfolio.py','ROBOT_PORTFOLIO_READY','stop_receipt.json')

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def root_path(p):
    p=Path(p).expanduser().resolve()
    if not p.is_relative_to(ROOT) or not p.is_file():
        raise ValueError('Expected a file inside the current project')
    return p
def rel(p):return p.relative_to(ROOT).as_posix()
def identifier(name):
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_-]{0,95}',name):raise ValueError('Invalid task ID')
    return name
def ws_path(robot,name):return ROOT/'workspaces'/robot/identifier(name)
def task_path(name):return ROOT/'tasks'/identifier(name)/'task.json'
def docs(robot):
    if robot=='panda':return (PORT/'models/franka_emika_panda/WORKBENCH_INTERFACE.md').read_text()
    if robot in ('g1','g1_hands'):
        s=(ROOT/'infrastructure/g1_basic_sim/INTERFACE.md').read_text()
        if robot=='g1_hands':
            s=s.replace('普通 G1 29 DoF 固定橡胶手版（无 Dex3-1）','G1 29 DoF 身体 + 双 Dex3-1（各7指关节）')
            s+='\n- 双手：原生 SDK2 rt/dex3/{left,right}/cmd 和 state；也可使用 /hand/{left,right}/joint_position（各7路）。具体消息定义见公开 SDK；此接口迁移后须独立物理验收。\n'
        return s
    if robot=='anymal_c':return (ROOT/'infrastructure/anymal_c_basic_sim/INTERFACE.md').read_text()
    if robot=='go2':
        return (ROOT/'infrastructure/go2_edu_sim/INTERFACE.md').read_text()
    return (PORT/'INTERFACE.md').read_text()
def write_script(p,action):
    p.write_text('#!/usr/bin/env bash\nset -e\ncd "$(dirname "$0")"\nsource ./env.sh\nexec python -B "$FRANKA_PROJECT_ROOT/infrastructure/task.py" '+action+' --workspace "$PWD" "$@"\n');p.chmod(0o755)
def prepare(a):
    name=identifier(a.task_id);robot=a.robot
    actual,source,default,driver,ready,receipt=ROBOTS[robot]
    ws=ws_path(robot,name);record=task_path(name)
    if ws.exists() or record.parent.exists() or (ROOT/'runs'/name).exists():raise FileExistsError(name)
    model=root_path(a.model) if a.model else source/default
    evaluation=root_path(a.evaluation) if a.evaluation else None
    budgets=dict(formal_runs=a.formal_runs,formal_seconds=a.formal_seconds,practice_runs=a.practice_runs,practice_seconds=a.practice_seconds,practice_max_seconds=a.practice_max_seconds)
    if any(v<1 for v in budgets.values()) or a.practice_max_seconds>a.practice_seconds:raise ValueError('Invalid resource budget')
    if not a.goal.strip():raise ValueError('Empty goal')
    if robot=='go2' and evaluation and read(evaluation).get('motion'):driver='run_go2_follow.py'
    initial_state=None
    if robot in ('panda','aloha','fr3_duo') and a.model:
        # Supervisor registration only; never alters or exposes the formal scene.
        from scene_preflight import inspect
        initial_state=inspect(model,getattr(a,'initial_source',None))
    # The public model and the private formal model are intentionally separate.
    ws.mkdir(parents=True);record.parent.mkdir()
    try:
        shutil.copytree(source,ws/'robot',ignore=shutil.ignore_patterns('.git','__pycache__','*.pyc'))
        if default!='scene.xml':shutil.copy2(ws/'robot'/default,ws/'robot/scene.xml')
        if robot in ('g1','g1_hands'):
            urdf=G1/'unitree_ros/robots/g1_description/g1_29dof_mode_18.urdf'
            if robot=='g1' and urdf.exists():shutil.copy2(urdf,ws/'robot'/urdf.name)
        for n in ('work','evidence'):(ws/n).mkdir()
        (ws/'skills').symlink_to(os.path.relpath(ROOT/'skills',ws),target_is_directory=True)
        (ws/'META_SKILL.md').symlink_to('skills/autonomous-robot-task-execution/SKILL.md')
        (ws/'CAPABILITY_INDEX.md').symlink_to('skills/CAPABILITY_INDEX.md')
        (ws/'artifact-cache').symlink_to(os.path.relpath(ROOT/'artifact_store',ws),target_is_directory=True)
        if robot in ('g1','g1_hands','go2'):
            sdk=GO/'vendor/unitree_sdk2_python' if robot=='go2' else G1/'unitree_sdk2_python'
            (ws/'sdk').symlink_to(os.path.relpath(sdk,ws),target_is_directory=True)
            (ws/'sdk_deps').symlink_to(os.path.relpath(GO/'deps',ws),target_is_directory=True)
        (ws/'TASK.txt').write_text(a.goal.strip()+'\n')
        shutil.copy2(ROOT/'infrastructure/robot-agent-AGENTS.md',ws/'AGENTS.md')
        lines=docs(robot).splitlines()
        # Retain actual interfaces; the launcher supplies resource and environment details.
        lines=[l for l in lines if not l.startswith('- 可选练习：') and not l.startswith('- 读数交付：')]
        text='\n'.join(lines).rstrip()
        text+='\n\n## 本地运行\n- 自主启停：source ./env.sh；./start_robot.sh；source ./ros_env.sh；./status_robot.sh；./stop_robot.sh。\n- 可选程序运行：./run_task.sh --formal -- COMMAND [ARGS...]；练习模式用 --practice [--model MODEL] [--seconds N]。运行器管理仿真、程序与停机，日志和退出结果见 evidence/<run>/。新生成的入口默认在公开资源沙箱中执行程序；如需 GPU 推理可加 --gpu。下载与公共能力库维护在执行前按授权进行。\n- 练习模型：./practice_robot.sh prepare --model robot/practice.xml；也可自行创建公开模型。单独启停：./practice_robot.sh start [--model MODEL] [--seconds N]；./practice_stop.sh。\n- 资源额度：正式 {formal_runs} 次、每次 {formal_seconds} 仿真秒；练习 {practice_runs} 次、累计 {practice_seconds} 秒、单次最多 {practice_max_seconds} 秒。\n'.format(**budgets)
        (ws/'INTERFACE.md').write_text(text)
        interface=dict(task_contract='open_ended_v1',robot=actual,backend=robot,resources=budgets,model='robot/scene.xml',library='skills/',artifact_cache='artifact-cache/',simulation_only=True)
        if robot=='panda':interface.update(model='robot/panda.xml',camera_names=['overhead','oblique'])
        if robot in ('go2','g1','g1_hands'):interface['sdk']='sdk/'
        atomic_json(ws/'interface.json',interface)
        (ws/'env.sh').write_text('export FRANKA_RENDER_BACKEND=egl\n_w="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"\nsource "$_w/../../../env.sh" || return 1\nexport CAP_WORKSPACE="$_w" ROBOT_PROVENANCE_WORKSPACE="$_w" ROBOT_CAPTURE_INLINE=1 PYTHONDONTWRITEBYTECODE=1\nexport PATH="$_w:$PATH"\nexport LD_LIBRARY_PATH="$CONDA_PREFIX/lib:${LD_LIBRARY_PATH:-}"\nexport PYTHONPATH="$_w/skills/robot-skill-runtime:$_w/sdk_deps:$_w/sdk:${PYTHONPATH:-}"\nunset _w\n')
        for n,action in [('start_robot.sh','start'),('stop_robot.sh','stop'),('status_robot.sh','status'),('practice_stop.sh','stop'),('run_task.sh','execute --isolated')]:write_script(ws/n,action)
        p=ws/'practice_robot.sh';p.write_text('#!/usr/bin/env bash\nset -e\ncd "$(dirname "$0")"\nsource ./env.sh\na="${1:-status}"; if [ "$#" -gt 0 ]; then shift; fi\ncase "$a" in start) a=practice-start;; status) a=status;; prepare) a=practice-model;; *) exit 2;; esac\nexec python -B "$FRANKA_PROJECT_ROOT/infrastructure/task.py" "$a" --workspace "$PWD" "$@"\n');p.chmod(0o755)
        p=ws/'cap';p.write_text('#!/usr/bin/env bash\nset -e\ncd "$(dirname "$0")"\nsource ./env.sh\nif [ "${1:-}" = catalog ]; then shift; exec python -B skills/update_index.py "$@"; fi\nexec python -B skills/robot-skill-runtime/cap.py "$@"\n');p.chmod(0o755)
        atomic_json(record,dict(task_id=name,robot=robot,workspace=rel(ws),model=rel(model),model_sha256=sha(model),evaluation=rel(evaluation) if evaluation else None,evaluation_sha256=sha(evaluation) if evaluation else None,driver=driver,budget=budgets,goal=a.goal.strip(),**({'initial_state':initial_state} if initial_state is not None else {})))
    except BaseException:
        shutil.rmtree(ws,ignore_errors=True);shutil.rmtree(record.parent,ignore_errors=True);raise
    return {'workspace':str(ws),'task_id':name,'robot':actual}

def bound(workspace):
    ws=Path(workspace).resolve()
    if ws.parent.parent!=ROOT/'workspaces':raise ValueError('Not a current task workspace')
    meta=read(task_path(ws.name));robot=meta['robot']
    if ws!=ROOT/meta['workspace'] or ws.parent.name!=robot:raise ValueError('Workspace binding mismatch')
    if (ws/'skills').resolve()!=ROOT/'skills':raise ValueError('Task must use the shared skills directory')
    model=root_path(ROOT/meta['model'])
    if sha(model)!=meta['model_sha256']:raise ValueError('Formal model changed')
    if meta['evaluation'] and sha(root_path(ROOT/meta['evaluation']))!=meta['evaluation_sha256']:raise ValueError('Evaluation data changed')
    return ws,meta,ROOT/'runs'/ws.name
def history(r):return sorted(p.parent for p in r.glob('*/launch.json'))
def current(r):
    active=[p for p in history(r) if manager.status(p)['driver_alive']]
    if len(active)>1:raise RuntimeError('Multiple active drivers')
    return active[0] if active else None
def parallel_allocations(task_id):
    # The instance manifests are the allocation records; no second ledger.
    runs=seconds=0
    for p in sorted((ROOT/'.practice_instances').glob('*/manifest.json')):
        row=read(p)
        if row['source_task']==task_id:
            runs+=int(row['practice_runs'])
            seconds+=int(row['practice_seconds'])
    return {'runs':runs,'seconds':seconds}

def status(r,budget):
    counts=dict(formal_runs=0,practice_runs=0,practice_reserved_seconds=0)
    for p in history(r):
        k=read(p/'kind.json')
        counts[k['kind']+'_runs']+=1
        if k['kind']=='practice':counts['practice_reserved_seconds']+=k['seconds']
    active=current(r)
    return dict(counts=counts,active_run=active.name if active else None,budget=budget,parallel_reserved=parallel_allocations(r.name))

def public_status(ws,r,budget):
    result=status(r,budget)
    # Report program lifecycle only; never expose private evaluator data.
    for run in reversed(history(r)):
        proof=ws/'evidence'/run.name/'program_result.json'
        if proof.is_file():
            row=read(proof)
            result['latest_program']={k:row.get(k) for k in (
                'run','state','program_exit_code','driver_stopped',
                'stop_receipt_present','task_effect','log','cleanup_errors')}
            break
    return result

def prepare_practice_model(ws,model):
    source=ws/'robot'/'scene.xml'
    target=ws/(model or 'robot/practice.xml')
    # Preserve relative MJCF asset/include paths. Never copy a private formal scene.
    if target.parent.resolve()!=source.parent.resolve() or target.suffix!='.xml':
        raise ValueError('Practice copy must be a new .xml in robot/')
    target=source.parent/target.name
    if not source.is_file() or not source.resolve().is_relative_to(source.parent):
        raise ValueError('Public base scene unavailable')
    with target.open('xb') as out:
        out.write(source.read_bytes())
    return dict(model=str(target.relative_to(ws)),source='robot/scene.xml',public_base_only=True)

def launch(ws,meta,r,practice,model,seconds,*,on_started=None):
    name=meta['robot'];actual,source,default,_,ready,receipt=ROBOTS[name]
    b=meta['budget'];kind='practice' if practice else 'formal'
    manager.RUNS.mkdir(exist_ok=True);r.mkdir(exist_ok=True)
    with (manager.RUNS/'.launch.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        s=status(r,b)
        reserved=s['parallel_reserved'] if practice else {'runs':0,'seconds':0}
        if s['counts'][kind+'_runs']+reserved['runs']>=b[kind+'_runs']:raise RuntimeError('Run resource budget exhausted')
        if practice:
            model=(ws/(model or 'robot/scene.xml')).resolve()
            if not model.is_relative_to(ws) or not model.is_file():raise ValueError('Practice model must be a file inside this workspace')
            limit=min(b['practice_max_seconds'],b['practice_seconds']-s['counts']['practice_reserved_seconds']-reserved['seconds'])
        else:model=ROOT/meta['model'];limit=b['formal_seconds']
        sec=min(float(seconds if seconds is not None else limit),limit)
        if not 1<=sec<=limit:raise ValueError('Invalid remaining run duration')
        env=os.environ.copy()
        for k in ('CAP_WORKSPACE','ROBOT_PROVENANCE_WORKSPACE','ROBOT_CAPTURE_INLINE','FRANKA_ROS_DOMAIN_ID'):env.pop(k,None)
        env.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',FRANKA_RENDER_BACKEND='egl',PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
        args=[];sdk_domain=None;preferred=87;driver=meta['driver']
        if name=='go2':
            preferred=next((d for d in (100,215,216,217,218,219,220) if not occupied_ports(d)),None)
            if preferred is None:raise RuntimeError('No free local SDK2 domain')
            env['FRANKA_ROS_DOMAIN_ID']=str(preferred)
            env['PYTHONPATH']=str(GO/'deps')+':'+str(GO/'vendor/unitree_sdk2_python')
            sdk_domain=preferred
            if practice and model.with_suffix('.motion.json').is_file():driver='run_go2_follow.py'
            args+=['--seed',str(s['counts'][kind+'_runs']+1)]
        elif name in ('g1','g1_hands'):
            preferred=choose_domain(87)
            sdk_domain=next((d for d in range(80,101) if d!=preferred and not occupied_ports(d)),None)
            if sdk_domain is None:raise RuntimeError('No separate local SDK2 domain')
            env['FRANKA_ROS_DOMAIN_ID']=str(preferred)
            env['PYTHONPATH']=str(GO/'deps')+':'+str(G1/'unitree_sdk2_python')+':'+str(ROOT/'robots/g1')+':'+str(ROOT/'skills/g1-position-velocity-locomotion/.runtime'/(__import__('sys').implementation.cache_tag+'-ort-1.23.2'))
            args+=['--sdk-domain',str(sdk_domain)]
            if name=='g1_hands':args+=['--hands']
        elif name=='anymal_c':
            env['PYTHONPATH']=str(GO/'deps');args+=['--seed',str(s['counts'][kind+'_runs']+1)]
        elif driver=='run_portfolio.py':args+=['--robot',actual]
        if not practice and meta['evaluation'] and (driver!='run_portfolio.py' or name=='aloha'):args+=['--evaluation-manifest',str(ROOT/meta['evaluation'])]
        run=kind+'_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ');dest=r/run
        result=manager.start(dest,model,None,PY,None,driver=ROOT/'infrastructure'/driver,driver_args=args,run_seconds=sec,child_env=env,preferred_domain=preferred)
        atomic_json(dest/'kind.json',dict(kind=kind,seconds=sec))
        if on_started is not None:on_started(dest)
        deadline=time.monotonic()+25
        while time.monotonic()<deadline:
            if not manager.status(dest)['driver_alive']:raise RuntimeError('Driver exited before ready; private run log retained')
            if ready in (dest/'driver.log').read_text(errors='replace'):
                domain=result['ros_domain_id'];launch_meta=read(dest/'launch.json')
                info=dict(run=run,ros_domain_id=domain,pid=launch_meta['pid'],pid_start_ticks=launch_meta['pid_start_ticks'])
                if sdk_domain is not None:info['sdk_domain_id']=sdk_domain
                atomic_json(ws/'.ros_connection.json',info)
                env_text=f'export ROS_DOMAIN_ID={domain} ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp\n'
                if sdk_domain is not None:env_text+=f'export G1_SDK_DOMAIN_ID={sdk_domain} GO2_SDK_DOMAIN_ID={sdk_domain}\n'
                (ws/'ros_env.sh').write_text(env_text)
                if sdk_domain is not None:atomic_json(ws/'.sdk_connection.json',dict(run=run,domain=sdk_domain,ros_domain=domain,interface='lo'))
                (ws/'evidence'/run).mkdir(exist_ok=True)
                out=dict(run=run,ros_domain=domain,ros_domain_id=domain,robot=actual,profile=name)
                if sdk_domain is not None:out.update(domain=sdk_domain,interface='lo')
                return out
            time.sleep(.1)
        if manager.status(dest)['driver_alive']:manager.stop(dest)
        raise RuntimeError('Driver startup timeout')
def stop(r,robot):
    p=current(r)
    if p is None:return dict(stopped=True,active_run=None)
    manager.stop(p);deadline=time.monotonic()+20
    while time.monotonic()<deadline:
        if not manager.status(p)['driver_alive']:
            return dict(run=p.name,stopped=True,receipt_present=(p/ROBOTS[robot][5]).is_file())
        time.sleep(.1)
    raise RuntimeError('Driver stop unconfirmed')
def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='action',required=True)
    x=sub.add_parser('prepare');x.add_argument('--robot',choices=ROBOTS,required=True);x.add_argument('--task-id',required=True);x.add_argument('--goal',required=True);x.add_argument('--model');x.add_argument('--evaluation');x.add_argument('--initial-source',choices=('model','keyframe'),help='Intended initial object poses for a new formal arm scene')
    for n,v in [('formal-runs',4),('formal-seconds',1800),('practice-runs',60),('practice-seconds',10800),('practice-max-seconds',300)]:x.add_argument('--'+n,type=int,default=v)
    for action in ('check','status','start','practice-start','practice-model','stop'):
        x=sub.add_parser(action);x.add_argument('--workspace',required=True);x.add_argument('--seconds',type=float);x.add_argument('--model')
    x=sub.add_parser('execute',help='Run an Agent-supplied local program with one simulation')
    x.add_argument('--workspace',required=True)
    x.add_argument('--isolated',action='store_true',help='Run the program with public filesystem mounts')
    x.add_argument('--gpu',action='store_true',help='Expose GPU devices to the isolated program')
    g=x.add_mutually_exclusive_group(required=True)
    g.add_argument('--formal',action='store_true');g.add_argument('--practice',action='store_true')
    x.add_argument('--seconds',type=float);x.add_argument('--model')
    x.add_argument('program',nargs=argparse.REMAINDER)
    sub.add_parser('robots')
    a=p.parse_args()
    if a.action=='robots':out={k:v[0] for k,v in ROBOTS.items()}
    elif a.action=='prepare':out=prepare(a)
    else:
        ws,meta,r=bound(a.workspace)
        if a.action in ('check','status'):out=public_status(ws,r,meta['budget'])
        elif a.action=='stop':out=stop(r,meta['robot'])
        elif a.action=='practice-model':out=prepare_practice_model(ws,a.model)
        elif a.action=='execute':
            from program_run import execute
            if a.isolated:os.environ["OCE_PUBLIC_CONTROLLER"]="1"
            if a.formal and a.model is not None:raise ValueError('Formal model is fixed by the task')
            argv=a.program[1:] if a.program[:1]==['--'] else a.program
            out=execute(ws,meta,r,practice=a.practice,model=a.model,seconds=a.seconds,argv=argv,
                        launch=launch,manager=manager,receipt_name=ROBOTS[meta['robot']][5],isolate=a.isolated,gpu=a.gpu)
            print(json.dumps(out,ensure_ascii=False,indent=2))
            raise SystemExit(0 if out['state']=='program_exited' and out['program_exit_code']==0
                             and out['driver_stopped'] and out['stop_receipt_present'] and not out['cleanup_errors'] else 1)
        else:out=launch(ws,meta,r,a.action=='practice-start',a.model,a.seconds)
    print(json.dumps(out,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
