"""Collect E3--E6 from immutable coordinator snapshots and archived sysu runs.

This adapter does not launch a solver, simulator, or robot. Missing observations and
infrastructure incidents are records, not synthetic failed physical runs.
"""
from registry import *

SNAP = HERE / "source-reports/E3-E6"
SAFETY = FRANKA / "analysis/offline_safety_20261214/results.json"
BATCH_ROOT = {
    "E3": "oce-acquisition-access-20261213",
    "E4": "oce-condition-adaptation-20261213",
    "E56": "oce-capability-update-20261213",
}
KINDS = {"practice": "练习", "reuse": "独立复用", "recovery": "运行环境恢复"}


def sources(label):
    return [SNAP/label/n for n in ("results.json", "PROTOCOL.md", "EXPERIMENT_REPORT.md")] + [SNAP/"manifest.json"]


def compact(value):
    if not isinstance(value, dict):
        return value
    return {k:v for k,v in value.items() if k not in {
        "policy_files", "files", "snapshots", "physical_runs", "timeline",
        "initial_assets", "initial_public", "file_manifest"}}


def safety_index():
    data = read(SAFETY)
    runs = data.get("runs", [])
    if isinstance(runs, dict):
        runs = list(runs.values())
    return {r["run_id"]:r for r in runs if r.get("run_id")}


def combine(values):
    values = list(values)
    if not values:
        return UNKNOWN
    if "FAIL" in values:
        return "FAIL"
    if all(x == "PASS" for x in values):
        return "PASS"
    return "INSUFFICIENT_TELEMETRY" if "INSUFFICIENT_TELEMETRY" in values else "见逐次记录"


def trial(parent, label, code, phase, observation, audits, *, kind=None, excluded=False):
    root = BASE / BATCH_ROOT[label]
    raw_id = observation.get("run_id")
    if not raw_id:
        key = observation.get("pose", phase)
        return add(parent+"--NOT-OBSERVED-"+key.upper(), ROWS[parent]["series"],
            ROWS[parent]["title"]+" · "+key+" 未形成物理观测",
            ROWS[parent]["robot"], level="记录", kind="未运行", parent=parent,
            status="未观察到物理运行", task="NOT_OBSERVED", safety="NOT_APPLICABLE",
            basis="原协议与协调回执", summary=observation.get("reason") or "未建立可评价的冻结候选；不记为机器人失败。",
            path=root, evidence=sources(label), meta=dict(observation=observation, physical_run=False))
    if label == "E3" or (label == "E56" and not raw_id.startswith("E6-")):
        path = root/"platform/runs"/code/raw_id
    else:
        path = root/"e2/private/runs"/raw_id
    outcome = first(observation.get("physical_status"), observation.get("observed"), observation.get("task_status"))
    original = first(observation.get("process_safety_status"), observation.get("safety"), observation.get("safety_status"))
    if isinstance(original, dict):
        original = original.get("status") or original.get("pass")
    if original is None:
        recorded = read(path/"evaluation.json") or read(path/"score.json")
        original = first(recorded.get("process_safety_status"), recorded.get("safety_status"), recorded.get("safety_pass"))
    audit = audits.get(raw_id)
    safe = audit.get("offline_safety_status") if audit else original
    files = None
    if raw_id.startswith(("E4-", "E6-")):
        files = {"evaluation.json": {
            "task_status": outcome, "safety_status": original,
            "sim_time_s": observation.get("simulation_s")}}
    row = run(parent, path, raw_id=raw_id, kind=kind or KINDS.get(phase,"正式"),
        outcome=outcome, safety=safe, files=files,
        extra=sources(label),
        basis="原物理结果与离线安全补评" if audit else "原协调台账与既有物理评分",
        summary=("排除出主要比较；保留真实物理活动。 " if excluded else "") + "阶段 "+phase,
        condition=ROWS[parent]["details"].get("condition"), task_scope=observation.get("pose"))
    row["details"].update(batch=ROWS[parent]["series"], chain=code, phase=phase,
        original_safety=original if original is not None else "NOT_RECORDED",
        original_observation=observation, excluded_from_primary=excluded, physical_run=True)
    if audit:
        row["details"]["offline_safety"] = audit
        row["details"]["offline_safety_source"] = str(SAFETY)
        link(row["id"], SAFETY, role="事后离线安全补评")
    for file in ("trace.npz","states.npz","execution.json","physical.json","physical.npz",
                 "safety.json","follow.json","evaluation.json","score.json","moving_target.json"):
        link(row["id"],path/file)
    public = root/"evidence"/raw_id
    for file in ("private.tgz","execution.json","review.json","follow.json","safety.json"):
        link(row["id"],public/file)
    return row


def incident(id, parent, label, description, details):
    return add(id, ROWS[parent]["series"], description, ROWS[parent]["robot"],
        level="记录", kind="基础设施中断", parent=parent, status="已单列",
        task="NOT_APPLICABLE", safety="NOT_APPLICABLE", basis="原始基础设施回执",
        summary="基础设施事件单列；不算新增求解样本、物理评价或机器人失败。",
        path=BASE/BATCH_ROOT[label], evidence=sources(label),
        meta=dict(physical_run=False, robot_failure=False, infrastructure=details))


def collect_e3(audits):
    label="E3"
    data=read(SNAP/label/"results.json")
    root=BASE/BATCH_ROOT[label]
    for code, chain in data["chains"].items():
        id="E3-"+code
        session=chain["solve"]
        valid=not chain.get("excluded_from_primary")
        kind="独立求解" if session.get("native_thread_id") and valid else "排除的非独立活动"
        supine=chain["independent_evaluations"]["supine"].get("physical_status","NOT_OBSERVED")
        details={k:chain.get(k) for k in ("order","excluded_from_primary","infrastructure_status",
            "effective_ready","request_to_ready_s","request_to_frozen_s","preparation_cost_s",
            "coverage_observed","coverage_evaluable","observed_incomplete_preparation_lower_bound_s",
            "freeze_reason","frozen_entry")}
        details.update(session, batch="E3", original_safety="NOT_FULLY_EVALUATED",
            reusable_session=chain.get("reuse",{}).get("session"), pairs=data["pairs"],
            not_pooled_with_historical_pilots=True)
        add(id,"E3","G1 外部获取许可 · "+code,"G1 29 DoF",kind=kind,
            status="基础设施中断或排除" if chain.get("infrastructure_status") else "已验收",
            task=supine,safety="见逐次记录",basis="E3 冻结协议与既有运行复核",
            summary="仅第 2 对形成完整 W/N 对照；不补缺失配对，不与历史先导合并估计。",
            path=[root,"/home/lihe/atest/"+BATCH_ROOT[label]+"/sessions/solve-"+code],
            evidence=sources(label),model="gpt-6.2-sol high default",
            wall=chain.get("request_to_ready_s"),wall_basis="原受理至 ready 墙钟秒；缺失时不补值",
            initial="零起身任务技能；公开本体、SDK、基础步态与通用依赖",
            cache="独立工作区任务缓存",net="允许自主外部获取" if session["condition"]=="W" else "任务指令禁止新外部获取；非硬断网",
            transfer="新会话复用单列",meta=details)
        for obs in chain["all_practice"]:
            trial(id,label,code,"practice",obs,audits)
        for obs in chain.get("excluded_practice",[]):
            trial(id,label,code,"practice",obs,audits,kind="排除练习",excluded=True)
        for pose,obs in chain["independent_evaluations"].items():
            trial(id,label,code,"formal",obs,audits)
        for obs in chain.get("reuse",{}).get("runs",[]):
            trial(id,label,code,"reuse",obs,audits)
        if chain.get("infrastructure_status"):
            incident(id+"--INFRA",id,label,"E3 "+code+" 基础设施记录",{
                "status":chain["infrastructure_status"],"evidence":chain.get("infrastructure_evidence"),
                "incomplete_preparation_lower_bound_s":chain.get("observed_incomplete_preparation_lower_bound_s")})
    # The preflight is an archived engineering observation, not an acquisition sample.
    for p in sorted((root/"platform/runs/CHECK").glob("*")):
        if RUN_PATTERN.fullmatch(p.name):
            parent="E3-PREFLIGHT"
            if parent not in ROWS:
                add(parent,"E3","公开执行通道预检","G1 29 DoF",level="记录",kind="基础设施预检",
                    status="历史预检",task="NOT_APPLICABLE",safety="见原记录",path=p.parent,
                    evidence=sources(label),meta=dict(physical_run=False,excluded_from_primary=True))
            trial(parent,label,"CHECK","practice",dict(run_id=p.name),audits,kind="基础设施预检",excluded=True)


def collect_e4(audits):
    label="E4"; data=read(SNAP/label/"results.json");root=BASE/BATCH_ROOT[label]
    for code in ("B2","C","R"):
        id="E4-"+code
        native=data["native_samples"].get("E4-"+code+"-SOLVE",{})
        acceptance=native.get("acceptance",{})
        turns=native.get("terminal_turns",[])
        identity=next((x.get("identity") for x in turns if isinstance(x,dict) and x.get("identity")),None)
        add(id,"E4","Go2 条件变化机制先导 · "+code,"Go2",
            kind="冻结基线复验" if code=="B2" else "独立求解",
            status="已验收",task=next(x["task_status"] for x in data["run_rows"]
                if x.get("phase")=="first" and x["run_id"].startswith(id+"-")),
            safety="见逐次记录",basis="E4 原协议、原任务与场景可见性记录",
            summary="机制先导独立报告；C 绕行保持可见，R 保留更新原功能。无新增能力条目。",
            path=root,evidence=sources(label),model="gpt-6.2-sol high default",
            wall=native.get("request_to_ready_wall_s"),wall_basis="原受理至 ready 墙钟秒",
            initial="B2 冻结保留产物" if code in ("B2","R") else "空任务工作目录；相同公共基础环境",
            net="允许自主外部获取",transfer="首用和异路线新会话复用分列",
            meta=dict(batch="E4",condition=code,acceptance=acceptance,identity=identity,
                native_thread_id=next((x["thread_ids"][0] for x in turns if isinstance(x,dict) and x.get("thread_ids")),None),
                not_pooled_with_E3_or_E5_E6=True, declared_resources=native.get("declared_resources"),
                native_timing={k:v for k,v in native.items() if "wall_s" in k}))
    for obs in data["run_rows"]:
        raw_id=obs["run_id"];code=raw_id.split("-")[1];parent="E4-"+code
        if obs["phase"].startswith("infrastructure"):
            incident(parent+"--BOOTSTRAP-01",parent,label,"E4 基线启动前基础设施中断",obs)
            continue
        row=trial(parent,label,code,obs["phase"],obs,audits)
        row["details"]["physical_review"]=compact(data["physical_runs"][raw_id])
    return data


def collect_e56(audits):
    label="E56";data=read(SNAP/label/"results.json");root=BASE/BATCH_ROOT[label]
    parents={}
    for code,chain in data["chains"].items():
        recovery=chain["batch"]=="recovery"
        batch="RESTORE" if recovery else chain["batch"]
        id=code if recovery else batch+"-"+code
        parents[code]=id
        session=(chain.get("recovery",{}).get("session",{}) if recovery else chain.get("solve",{}))
        timing=chain.get("candidate_timing") or {}
        primary=next(iter(chain["planned_outcomes"].values()))
        details=dict(batch=batch,chain=code,condition=chain["condition"],pair=chain.get("pair"),
            native_thread_id=session.get("thread_id"),accepted_at_epoch=session.get("accepted_at_epoch"),
            candidate_timing=timing,planned_outcomes=chain["planned_outcomes"],
            capability_classification=chain.get("capability_classification"),
            capability_change=compact(chain.get("capability_change",{})),
            same_function_update=data["library_update"],not_pooled_with_historical_pilots=True)
        add(id,batch,("运行环境恢复 · " if recovery else "同能力保存、复用与更新 · ")+code,chain["robot"],
            kind="独立恢复" if recovery else "独立求解",status="complete",task=primary["status"],
            safety="见逐次记录",basis="冻结协议、实际入口与独立物理结果",
            summary=("恢复使用已验收保留资产；不是新能力。" if recovery else
                "E5 仅仰卧通过，W/N 描述性配对。" if batch=="E5" else
                "E6 首用与复用 8/8 PASS；就绪时间未显示一致方向；任务饱和，不区分更新与新获取。"),
            path=[root,"/home/lihe/atest/"+BATCH_ROOT[label]],evidence=sources(label),
            model="gpt-6.2-sol high default",wall=timing.get("to_ready_wall_s"),
            wall_basis="原受理至 ready；C1 扣除已记账基础设施中断，原始墙钟另存",
            initial="已验收保留资产" if recovery or chain["condition"]=="R" else "空任务工作区，统一公开基础环境",
            net="不允许新增外部获取" if chain["condition"]=="N" else "允许自主外部获取",
            transfer="同功能更新与环境恢复均不计新增能力",meta=details)
    for obs in data["runs"]:
        trial(parents[obs["chain"]],label,obs["chain"],obs["phase"],obs,audits)
    for code,event in data.get("infrastructure_interruptions",{}).items():
        incident(parents[code]+"--INFRA",parents[code],label,code+" 基础设施中断与原提交恢复",event)
    for code,chain in data["chains"].items():
        if chain.get("post_freeze_infrastructure_interruption"):
            incident(parents[code]+"--POST-FREEZE-INFRA",parents[code],label,
                code+" 冻结后部署环境中断",chain["post_freeze_infrastructure_interruption"])
    return data


def collect_recent():
    audits=safety_index()
    collect_e3(audits)
    collect_e4(audits)
    data=collect_e56(audits)
    for parent in list(ROWS.values()):
        if parent["series"] not in {"E3","E4","E5","E6","RESTORE"} or parent["level"]!="会话":
            continue
        children=[r for r in ROWS.values() if r.get("parent")==parent["id"] and r["level"]=="运行"]
        parent["safety"]=combine(r["safety"] for r in children if r["kind"] not in {"练习","排除练习","基础设施预检"})
        parent["details"]["offline_safety_coverage"]={
            "covered_runs":sum("offline_safety" in r["details"] for r in children),
            "physical_runs":len(children), "source":str(SAFETY) if audits else None}
    added=[r for r in ROWS.values() if r["series"] in {"E3","E4","E5","E6","RESTORE"}]
    tally={s:dict(Counter(r["kind"] for r in added if r["series"]==s)) for s in ("E3","E4","E5","E6","RESTORE")}
    e56=[r for r in added if r["series"] in {"E5","E6","RESTORE"} and r["level"]=="运行"]
    assert sum(r["kind"]!="练习" for r in e56)==26
    assert sum(r["kind"]=="练习" for r in e56)==31
    write_json("maintenance/e3-e6-20261214/collection-summary.json",dict(
        row_count=len(added),by_series=tally,formal_reuse_recovery=26,practice=31,
        new_physics_runs=0,new_solver_sessions=0,safety_sidecar=str(SAFETY),
        safety_sidecar_present=SAFETY.is_file(),shared_capability_new_count=data["library_update"]["new_capabilities"]))
