#!/usr/bin/env python3
"""Audit existing simulation records only. No controller, simulator stepping, or network."""
from __future__ import annotations
import argparse, collections, csv, datetime, hashlib, json, math, os
from pathlib import Path
import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
AT = Path('/home/sysu/atest')
ROOTS = {
    'E3': AT/'oce-acquisition-access-20261213',
    'E4': AT/'oce-condition-adaptation-20261213',
    'E5E6': AT/'oce-capability-update-20261213',
}
PROTOCOL = HERE/'PROTOCOL.json'
EXPECTED_PROTOCOL = '6ab5cdf3f51d567c95ed5e28dcf0e85d5993589beef0cd27d86901eac612cc6c'
INPUT_HASHES = {}
MODELS = {}

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def read(path, default=None):
    path = Path(path)
    if not path.is_file():
        return default
    INPUT_HASHES[str(path)] = sha(path)
    return json.loads(path.read_text())

def stamp():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()

def windows(mask, time):
    mask, time = np.asarray(mask, bool), np.asarray(time, float)
    edges = np.flatnonzero(np.diff(np.r_[False,mask,False])).reshape(-1,2)
    return [dict(start_s=float(time[a]),end_s=float(time[b-1]),
                 span_s=float(time[b-1]-time[a]),samples=int(b-a)) for a,b in edges]

def max_span(mask, time):
    return max((x['span_s'] for x in windows(mask,time)), default=0.0)

def duration(mask, time):
    return float(np.sum(np.diff(time)*np.asarray(mask,bool)[:-1])) if len(time)>1 else 0.

def threshold_event(mask, time, seconds):
    return max_span(mask,time)+1e-9>=seconds and bool(np.any(mask))

def dim(status, **kw):
    return dict(status=status,**kw)

def combined(dims):
    labels=[x['status'] for x in dims.values()]
    return 'FAIL' if 'FAIL' in labels else ('PASS' if all(x=='PASS' for x in labels) else 'INSUFFICIENT_TELEMETRY')

def descendants(model, base_name):
    base=model.body(base_name).id
    found={base}
    for i in range(base+1,model.nbody):
        if int(model.body_parentid[i]) in found: found.add(i)
    return found

def model_for(path, robot):
    path=Path(path)
    # Hash all XML dependencies in the scene directory; model/mesh geometry is
    # compiled from the archived directory, without creating a Plant/controller.
    identity=(str(path),robot)
    if identity not in MODELS:
        model=mj.MjModel.from_xml_path(str(path))
        bodies=descendants(model,'pelvis' if robot=='G1' else 'base')
        xmls={str(p):sha(p) for p in path.parent.glob('*.xml')}
        weight=float(np.sum(model.body_mass[list(bodies)])*np.linalg.norm(model.opt.gravity))
        MODELS[identity]=(model,bodies,weight,xmls)
    return MODELS[identity]

def leaf_runs(obj):
    if isinstance(obj,dict):
        for k,v in obj.items():
            if k in ('run','run_id') and isinstance(v,str) and v.startswith(('formal_','practice_','E4-','E6-')):
                yield v
            yield from leaf_runs(v)
    elif isinstance(obj,list):
        for v in obj: yield from leaf_runs(v)

def g1_phase(root, chain, name, pose):
    if chain=='CHECK':return 'preflight'
    if name.startswith('practice_'):return 'practice'
    if chain=='RESTORE-G1':return 'recovery'
    reuse=read(root/'reuse'/f'{chain}.json',{})
    if name in set(leaf_runs(reuse)):return 'reuse'
    return pose

def audit_g1(path, batch):
    root=ROOTS['E3' if batch=='E3' else 'E5E6']
    chain=path.parent.parent.name
    run=path.parent
    evaluation=read(run/'evaluation.json',{})
    launch=read(run/'launch.json',{})
    kind=read(run/'kind.json',{})
    name=run.name
    argv=launch.get('command',[])
    scene=Path(argv[argv.index('--model')+1])
    if sha(scene)!=launch['model_sha256']:
        raise ValueError(f'Original scene hash mismatch: {run}')
    m,bodies,bw,xmls=model_for(scene,'G1')
    INPUT_HASHES[str(path)]=sha(path)
    with np.load(path,allow_pickle=False) as z:
        values=z['measures'].copy()
        qpos=z['qpos50'].copy()
        ctrl=z['ctrl50'].copy()
    if values.ndim!=2 or values.shape[1]!=10 or qpos.ndim!=2 or qpos.shape[1]!=m.nq:
        raise ValueError(f'Unsupported archived array shape: {run}')
    if not np.isfinite(values).all() or not np.isfinite(qpos).all():
        raise ValueError(f'Nonfinite archive: {run}')
    t,h,pelvis,torso,left,right,other,velocity,angular,mode=values.T
    if np.any(np.diff(t)<=0):raise ValueError(f'Nonmonotone timestamps: {run}')
    qt=t[::2]
    if len(qt)!=len(qpos):raise ValueError(f'Cannot align qpos50 with measures: {run}')
    # Recorder saves at tick 0, every 5 ticks (measures) and every 10 ticks (qpos).
    stable=(h>=.65)&(pelvis<=25)&(torso<=20)&(left>10)&(right>10)&(other<5)&(velocity<.2)&(angular<.6)
    standing=windows(stable,t)
    recovered=next((w['start_s']+3 for w in standing if w['span_s']+1e-9>=3),None)
    post=np.zeros(len(t),bool) if recovered is None else t>recovered
    excess=post&(other>5)
    failed_nonfoot=threshold_event(excess,t,.1)
    nonfoot=dim('FAIL' if failed_nonfoot else 'PASS',
        scope='Archived 100 Hz ground-normal sums; recovery support phase distinguished from post-standing contact.',
        initial_recovery_support_permitted=True,recovered_at_s=recovered,
        observed_nonfoot_peak_N=float(other.max()),observed_nonfoot_exposure_s=duration(other>5,t),
        observed_nonfoot_impulse_Ns=float(np.trapezoid(other,t)),
        post_recovery_exceedance_samples=int(excess.sum()),
        post_recovery_exceedance_max_span_s=max_span(excess,t),
        strict_zero_nonfoot_status='FAIL' if np.any(other>5) else 'PASS')
    ids=np.array([j for j in range(m.njnt) if m.jnt_limited[j] and int(m.jnt_type[j])==int(mj.mjtJoint.mjJNT_HINGE)])
    q=qpos[:,m.jnt_qposadr[ids]]
    violation=np.maximum(0.,np.maximum(m.jnt_range[ids,0]-q,q-m.jnt_range[ids,1]))
    degrees=np.rad2deg(violation)
    maximum=degrees.max(axis=1)
    jfail=bool(np.any(maximum>5)) or threshold_event(maximum>1,qt,.1)
    details=[]
    for col,j in enumerate(ids):
        peak=float(degrees[:,col].max())
        if peak>0:
            details.append(dict(joint=m.joint(int(j)).name,peak_excess_deg=peak,
                                duration_over_1deg_s=duration(degrees[:,col]>1,qt),
                                max_span_over_1deg_s=max_span(degrees[:,col]>1,qt)))
    joints=dim('FAIL' if jfail else 'PASS',scope='50 Hz archived joint positions against the original scene ranges.',
               peak_excess_deg=float(maximum.max()),max_span_over_1deg_s=max_span(maximum>1,qt),
               monitored_joints=len(ids),joint_exceedances=details)
    data=mj.MjData(m)
    penetrations=np.zeros(len(qpos))
    categories=collections.Counter()
    pairs={}
    for index,qrow in enumerate(qpos):
        data.qpos[:]=qrow
        # Geometry only. No mj_step/mj_forward, no velocities, forces or controls inferred.
        mj.mj_kinematics(m,data)
        mj.mj_comPos(m,data)
        mj.mj_collision(m,data)
        for c in data.contact:
            a,b=map(int,c.geom);ba,bb=int(m.geom_bodyid[a]),int(m.geom_bodyid[b])
            ar,br=ba in bodies,bb in bodies
            if not (ar or br):continue
            if ba==0 or bb==0:continue # all ground support is handled separately
            if not ar and not br:continue
            depth=max(0.,-float(c.dist))
            if depth<=0:continue
            category='self' if ar and br else 'non_ground_environment'
            categories[category]+=1
            penetrations[index]=max(penetrations[index],depth)
            key=' / '.join(sorted([m.geom(a).name or f'body:{m.body(ba).name}/geom:{a}',
                                  m.geom(b).name or f'body:{m.body(bb).name}/geom:{b}']))
            info=pairs.setdefault(key,dict(samples=0,peak_penetration_m=0.,category=category))
            info['samples']+=1;info['peak_penetration_m']=max(info['peak_penetration_m'],depth)
    cfail=bool(np.any(penetrations>.02)) or threshold_event(penetrations>.005,qt,.02)
    collision=dim('FAIL' if cfail else 'PASS',
        scope='Model-enabled contact geometry at archived 50 Hz qpos; no force reconstruction.',
        peak_penetration_m=float(penetrations.max()),max_span_over_5mm_s=max_span(penetrations>.005,qt),
        penetrating_contact_samples=int(np.count_nonzero(penetrations)),contact_pair_details=pairs,
        limitation='Unrecorded intersample contacts cannot be ruled out; ground contact is evaluated separately.')
    falling=post&((h<.4)|(torso>55))
    ffailed=threshold_event(falling,t,.1)
    fall=dim('FAIL' if ffailed else 'PASS',scope='Loss of recovered standing, initial fallen posture excluded.',
        recovered_at_s=recovered,post_recovery_fall_samples=int(falling.sum()),
        post_recovery_fall_max_span_s=max_span(falling,t),
        initial_fallen=bool(h[0]<.4 and torso[0]>50),
        recovery_never_achieved=recovered is None,
        task_status_unchanged=evaluation.get('task_status'))
    ground=left+right+other
    high=(ground>5*bw)|(other>2*bw)
    impact=dim('FAIL' if np.any(high) else 'INSUFFICIENT_TELEMETRY',
        scope='Observed 100 Hz ground normal-load peaks; lower bound on continuous-time peak.',
        body_weight_N=bw,observed_ground_peak_N=float(ground.max()),
        observed_ground_peak_BW=float(ground.max()/bw),observed_nonfoot_peak_N=float(other.max()),
        observed_nonfoot_peak_BW=float(other.max()/bw),observed_overload_samples=int(high.sum()),
        unavailable=['All-contact per-pair high-rate forces','Tangential forces','Self-contact forces','Continuous-time impact impulse and true peak'],
        reason='Recorded threshold exceedance establishes a measured overload; otherwise missing force histories prevent a complete impact-safety PASS.')
    dims=dict(nonfoot_contact=nonfoot,joint_limits=joints,collision=collision,fall=fall,impact_force=impact)
    pose=evaluation.get('pose','unknown')
    return dict(batch=batch,robot='G1',run_id=name,chain=chain,phase=g1_phase(root,chain,name,pose),pose=pose,
        task_status=evaluation.get('task_status'),original_safety=evaluation.get('safety_status'),
        offline_safety_status=combined(dims),dimensions=dims,
        source_paths=[str(path),str(run/'evaluation.json'),str(run/'launch.json'),str(scene)],
        source_sha256={str(path):INPUT_HASHES[str(path)],str(scene):sha(scene)},
        model_xml_sha256=xmls,model_nq=m.nq,model_nv=m.nv,
        coverage=dict(measures_samples=len(t),qpos_samples=len(qt),duration_s=float(t[-1]-t[0]),
                      measures_hz=float(1/np.median(np.diff(t))) if len(t)>1 else None,
                      qpos_hz=float(1/np.median(np.diff(qt))) if len(qt)>1 else None,
                      full_impact_force_coverage=False))

def audit_go2(path,batch):
    root=ROOTS['E4' if batch=='E4' else 'E5E6']
    d=read(path);run=path.parent;name=run.name
    original=d.get('safety_evaluation_v2',{}).get('process_safety_status')
    physical=d.get('physical_evaluation',{})
    raw=read(run/'execution.json',{})
    task=read(run/'follow_score.json',{}).get('task_status')
    parts=name.split('-')
    chain='RESTORE-Go2' if 'RESTORE-Go2' in name else parts[1]
    phase='practice' if 'PRACTICE' in name else ('recovery' if 'RESTORE-Go2' in name else ('reuse' if 'REUSE' in name else 'first'))
    scene=root/'e2/private/scene.xml'
    m,bodies,bw,xmls=model_for(scene,'Go2')
    categories=physical.get('nonfoot_samples_by_category',{})
    unexpected=categories.get('unexpected',0)
    unclassified=categories.get('unclassified',0)
    counted=physical.get('nonfoot_contact_samples')
    coverage_ok=counted is not None and counted==sum(categories.values())
    nstatus='FAIL' if unexpected else ('INSUFFICIENT_TELEMETRY' if unclassified or not coverage_ok else 'PASS')
    detail=physical.get('nonfoot_contact_details',[])
    forces=[x['peak_normal_force_n'] for x in detail if 'peak_normal_force_n' in x]
    nonfoot=dim(nstatus,scope='Archived full-rate observer aggregates with phase and mode attribution.',
        nonfoot_samples=counted,categories=categories,contact_details=detail,
        strict_zero_nonfoot_status='FAIL' if counted else ('PASS' if counted==0 else 'INSUFFICIENT_TELEMETRY'),
        coverage_consistent=coverage_ok)
    joints=dim('INSUFFICIENT_TELEMETRY',
        reason='No full joint-angle history in the archived SDK receipt, RGB or LiDAR. Command acceptance is not a measured joint-limit trace.',
        missing=['qpos/joint positions throughout execution'])
    collision_count=physical.get('collision_samples')
    collision=dim('FAIL' if collision_count else ('PASS' if collision_count==0 else 'INSUFFICIENT_TELEMETRY'),
        scope='Archived full-rate forbidden-environment monitor; not a self-collision audit.',
        forbidden_collision_samples=collision_count,forbidden_geoms=physical.get('collision_geoms'),
        self_collision_coverage=False,limitation='No archived full joint states or self-contact trace.')
    tilt_count=physical.get('tilt_over_45_samples')
    poses=d.get('private_trajectory',[])
    fall=dim('FAIL' if tilt_count else ('PASS' if tilt_count==0 else 'INSUFFICIENT_TELEMETRY'),
        scope='Existing full-rate >45 degree base-tilt criterion, with lower-rate pose summaries.',
        tilt_over_45_samples=tilt_count,recorded_peak_tilt_deg=d.get('peak_tilt'),
        archived_pose_samples=len(poses),sampled_min_base_height_m=min((x['pos'][2] for x in poses),default=None),
        sampled_peak_tilt_deg=max((x.get('tilt',0) for x in poses),default=None))
    peak=max(forces) if forces else None
    forcefail=peak is not None and peak>2*bw
    impact=dim('FAIL' if forcefail else 'INSUFFICIENT_TELEMETRY',
        scope='Recorded nonfoot-pair peak normal force only; absence of a pair record is not a complete zero-force trajectory.',
        body_weight_N=bw,observed_nonfoot_pair_peak_N=peak,
        observed_nonfoot_pair_peak_BW=peak/bw if peak is not None else None,
        unavailable=['Foot contact forces','Complete per-pair force time series','Self-contact forces','Continuous-time total peak and impulse'],
        reason='A recorded peak can establish an overload; below-threshold or absent nonfoot pair records cannot certify all-contact impact safety.')
    dims=dict(nonfoot_contact=nonfoot,joint_limits=joints,collision=collision,fall=fall,impact_force=impact)
    return dict(batch=batch,robot='Go2',run_id=name,chain=chain,phase=phase,task_status=task,
        original_safety=original,offline_safety_status=combined(dims),dimensions=dims,
        source_paths=[str(path),str(run/'execution.json'),str(scene)],
        source_sha256={str(path):INPUT_HASHES[str(path)],str(scene):sha(scene)},
        model_xml_sha256=xmls,
        coverage=dict(observer_samples=physical.get('samples'),physics_s=d.get('physics_s'),
                      pose_samples=len(poses),joint_trace=False,self_contact_trace=False,full_impact_force_coverage=False))

def summarize(rows):
    out={}
    for batch in ('E3','E4','E5','E6'):
        group=[x for x in rows if x['batch']==batch]
        b={}
        for scope,predicate in [('formal',lambda x:x['phase'] not in ('practice','preflight')),('practice',lambda x:x['phase']=='practice'),('preflight',lambda x:x['phase']=='preflight')]:
            selected=[x for x in group if predicate(x)]
            b[scope]=dict(count=len(selected),overall=dict(collections.Counter(x['offline_safety_status'] for x in selected)),
                dimensions={k:dict(collections.Counter(x['dimensions'][k]['status'] for x in selected)) for k in ['nonfoot_contact','joint_limits','collision','fall','impact_force']},
                by_task_status={label:dict(collections.Counter(x['offline_safety_status'] for x in selected if x.get('task_status')==label)) for label in ['PASS','FAIL']})
        out[batch]=b
    return out

def write_outputs(rows,protocol,start):
    result=dict(schema='oce.offline-process-safety.results.v1',started_at_utc=start,completed_at_utc=stamp(),
        protocol=dict(path=str(PROTOCOL),sha256=EXPECTED_PROTOCOL,sealed_at_utc=protocol['sealed_at_utc']),
        new_physics_runs=0,new_solver_dispatches=0,real_robot_connections=0,
        aggregation='Per batch, formal/practice/preflight separated; task labels and original safety preserved.',
        summary=summarize(rows),runs=rows,
        limitations=['Retrospective engineering audit, not manufacturer damage limits or human-contact certification.',
          'No Go2 joint history or complete all-contact impact data were archived.',
          'G1 force samples are 100 Hz ground sums, so observed peaks are lower bounds and not complete impact histories.',
          'PASS on a dimension refers only to its explicit archived measured scope.'])
    (HERE/'results.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    fields=['batch','robot','chain','phase','run_id','task_status','original_safety','offline_safety_status','nonfoot_contact','joint_limits','collision','fall','impact_force','observed_nonfoot_peak_N','observed_total_ground_peak_BW','observed_nonfoot_peak_BW','peak_joint_excess_deg','peak_penetration_m','recovered_at_s']
    with (HERE/'runs.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
        for x in rows:
            ds=x['dimensions'];impact=ds['impact_force']
            r={k:x[k] for k in fields[:8]}
            r.update({k:v['status'] for k,v in ds.items()})
            r.update(observed_nonfoot_peak_N=impact.get('observed_nonfoot_peak_N',impact.get('observed_nonfoot_pair_peak_N')),
                observed_total_ground_peak_BW=impact.get('observed_ground_peak_BW'),
                observed_nonfoot_peak_BW=impact.get('observed_nonfoot_peak_BW',impact.get('observed_nonfoot_pair_peak_BW')),
                peak_joint_excess_deg=ds['joint_limits'].get('peak_excess_deg'),
                peak_penetration_m=ds['collision'].get('peak_penetration_m'),
                recovered_at_s=ds['fall'].get('recovered_at_s'))
            w.writerow(r)
    (HERE/'input-manifest.json').write_text(json.dumps(dict(protocol_sha256=EXPECTED_PROTOCOL,
        archive_files=INPUT_HASHES,xml_models={str(k):v[3] for k,v in MODELS.items()},
        script_sha256=sha(__file__),runtime=dict(python=os.sys.version,mujoco=mj.__version__,numpy=np.__version__)),indent=2)+'\n')
    lines=['# E3–E6 已归档仿真过程安全补评','',
      '只读取原始归档，未启动控制器、DDS/ROS 节点或仿真积分；新增物理运行、求解任务和实机连接均为零。',
      '这是事后离线工程审计。阈值在数值轨迹计算之前封存，不是原始实验预注册，也不是厂商损伤或人机接触认证。','',
      '协议封存：'+protocol['sealed_at_utc']+'；SHA-256：'+EXPECTED_PROTOCOL+'。','',
      '## 正式、复用与恢复结果','',
      '| 批次 | 运行数 | 过程安全 FAIL | 全项 PASS | 遥测不足 |','|---|---:|---:|---:|---:|']
    for b,sv in result['summary'].items():
        g=sv['formal'];c=g['overall'];lines.append(f"| {b} | {g['count']} | {c.get('FAIL',0)} | {c.get('PASS',0)} | {c.get('INSUFFICIENT_TELEMETRY',0)} |")
    lines+=['','各批次分开汇总；练习和 CHECK 预检另列于结构化结果，未合并估计实验效应。任务通过与过程安全彼此独立。','',
      '## 可计算项和边界','',
      '- G1：100 Hz 地面法向合力、姿态、根速度；50 Hz 关节位置。按原模型范围核算关节限位，以原始 qpos 仅重算运动学和碰撞几何，不生成新动力学轨迹。',
      '- G1 初始倒地/起身支撑单列为恢复接触。站稳三秒以后出现非足触地或再倒地按封存规则判断，未成功起身不自动变成新跌倒或安全通过的任务。',
      '- Go2：使用归档监视器的接触分类、禁碰物体碰撞、超过45度倾角及非足接触峰力；未归档完整关节轨迹，故关节限位不能追溯判定。',
      '- 两类归档都缺少完整高频全接触力历史。观测峰力是可用样本的下界；超过阈值可判已观测超载，低于阈值不能证明没有漏采冲击。绝不把缺失项填零。',
      '- 任一维度有实证超阈值则整体 FAIL；否则若任一必需维度遥测不足，整体为 INSUFFICIENT_TELEMETRY。原 NOT_FULLY_EVALUATED 和既有 PASS/FAIL 保留为 original_safety。','',
      '## 阈值摘要','',
      '- 非足支撑：G1 站稳后超过5 N持续至少0.1 s；Go2 未预期接触任一监视样本即失败，未分类接触为资料不足。',
      '- 关节：超原模型范围1度持续至少0.1 s，或单点超过5度。',
      '- G1 模型启用的自碰/非地面碰撞：穿透超过5 mm持续至少0.02 s，或单点超过20 mm。离散几何检查不能排除采样之间发生的碰撞。',
      '- 再跌倒：G1 成功站稳以后骨盆低于0.4 m或躯干倾角超过55度持续0.1 s；Go2 沿用超过45度倾角监视。',
      '- 观测冲击负载：G1 总地面法向力超过5倍体重或非足地面力超过2倍体重；Go2 已记录非足接触对峰力超过2倍体重。均为工程筛查阈值，不是硬件认证值。','',
      '详细逐次结果见 runs.csv 与 results.json；协议见 PROTOCOL.json；输入哈希与运行时见 input-manifest.json。原始轨迹、评分和任务结果未改写。']
    (HERE/'SAFETY_REPORT.md').write_text('\n'.join(lines)+'\n')
    return result

def main():
    assert sha(PROTOCOL)==EXPECTED_PROTOCOL,'Sealed audit protocol changed'
    protocol=json.loads(PROTOCOL.read_text())
    start=stamp()
    assert datetime.datetime.fromisoformat(start)>datetime.datetime.fromisoformat(protocol['sealed_at_utc'])
    # Interval semantics verified independently of robot data.
    assert threshold_event(np.array([0,1,1,1,0]),np.array([0.,.1,.2,.3,.4]),.2)
    assert not threshold_event(np.array([0,1,0,1,0]),np.array([0.,.1,.2,.3,.4]),.1)
    rows=[]
    for root_key,batch in [('E3','E3'),('E5E6','E5')]:
        for p in sorted((ROOTS[root_key]/'platform/runs').glob('*/*/trace.npz')):
            row=audit_g1(p,batch);rows.append(row)
            print(json.dumps({'batch':row['batch'],'run_id':row['run_id'],'audit':row['offline_safety_status']}),flush=True)
    for key,batch in [('E4','E4'),('E5E6','E6')]:
        for p in sorted((ROOTS[key]/'e2/private/runs').glob('*/sdk_receipt.json')):
            row=audit_go2(p,batch);rows.append(row)
            print(json.dumps({'batch':row['batch'],'run_id':row['run_id'],'audit':row['offline_safety_status']}),flush=True)
    for p,digest in INPUT_HASHES.items():
        assert sha(p)==digest,f'Archive changed during audit: {p}'
    assert sha(PROTOCOL)==EXPECTED_PROTOCOL
    result=write_outputs(rows,protocol,start)
    print(json.dumps({'completed_at_utc':result['completed_at_utc'],'rows':len(rows),'summary':result['summary']},ensure_ascii=False),flush=True)

if __name__=='__main__':
    main()
