import collections
from datetime import datetime,timezone
import json
from pathlib import Path
import subprocess
import sys
import time
import acceptance
import hashlib

HERE=acceptance.HERE
RAW=acceptance.RAW
REC=acceptance.REC

def atomic(path,text):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(text)
    tmp.replace(path)

def utc(timestamp):
    return datetime.fromtimestamp(timestamp,timezone.utc).strftime("%H:%M:%SZ") if timestamp else "—"

def formal(row,label):
    result=row["technical"].get(label)
    if not result:
        return "未评" if row["method"]=="valid_no_delivery" else "缺测"
    flag="严格通过" if result["sustained"] else "严格未通过"
    return f'{flag}，退出后 {result["span_s"]:.3f} 秒'

def analyze():
    for folder,manifest in ((HERE.parent,"freeze.sha256"),(HERE,"recovery.sha256"),(HERE,"concurrency.sha256")):
        for line in (folder/manifest).read_text().splitlines():
            checksum, name = line.split(None,1)
            path = folder/name
            if folder==HERE and manifest!="compat-py310.sha256" and (HERE/"pre-py310"/name).is_file():
                path = HERE/"pre-py310"/name
            assert acceptance.get_hash(path)==checksum, str(path)
    subprocess.run(["sha256sum","-c","compat-py310.sha256"],cwd=HERE,check=True,capture_output=True)
    results=acceptance.audit()
    acceptance.publish(results)
    by_group={g:[r for r in results if r["condition"]==g] for g in ("A0","A1","A2")}
    valid={"valid_formal","valid_no_delivery"}
    missing=[r for r in results if r["method"] not in valid]
    plan=json.loads((HERE/"ATTEMPTS.json").read_text())
    starts={}
    for row in plan:
        seat=row["id"]
        record=json.loads((REC/"dispatch"/f"{seat}.closed.json").read_text())
        identity=record["native"].get("turns") or []
        starts[seat]=(identity[0]["at"] if identity else None,record["closed"])
    overlap=[]
    for i,left in enumerate(plan):
        for right in plan[i+1:]:
            a,b=left["id"],right["id"]
            a0,a1=starts[a]
            b0,b1=starts[b]
            if a0 and b0 and min(a1,b1)>max(a0,b0):
                overlap.append((a,b,utc(max(a0,b0)),utc(min(a1,b1))))
    lines=["# G1 最小消融独立验收","",
           f'原登记九个目标席，恢复队列关闭八席。合并有效席 {sum(r["method"] in valid for r in results)}/9，双起点严格且报告符合要求 {sum(r["success"] for r in results)} 席，设施或归因未明缺测 {len(missing)} 席。',
           "历史停机时两次启动、一个有效席和一个设施中断席。历史 A1-1 已保留，恢复版 a1-1-r1 计入 A1-1 同一目标位。包括历史中断在内的总尝试为十次。原 A0-1 两起点从原轨迹复算，沿用原运行。",
           "","| 条件 | 计划目标 | 历史及恢复尝试 | 有效 | 双起点严格交付 | 缺测 |",
           "| --- | ---: | ---: | ---: | ---: | ---: |"]
    for group,rows in by_group.items():
        lines.append(f'| {group} | 3 | {3+(group=="A1")} | {sum(r["method"] in valid for r in rows)} | {sum(r["success"] for r in rows)} | {sum(r["method"] not in valid for r in rows)} |')
    lines+=["","| 尝试 | S | H | 状态 | 求解报告复核 |","| --- | --- | --- | --- | --- |"]
    for row in results:
        note=str(row.get("report","")).replace("|","／").replace("\n"," ")
        lines.append(f'| {row["seat"]} | {formal(row,"S")} | {formal(row,"H")} | {row["method"]} | {note} |')
    lines+=["","## 运行重叠与恢复","",
            "恢复版 v1 启动替代席。用户随后授权两席并发，从 A2-1 开始采用 v2。重复练习保留同一会话、工作区和预算。正评仅在设施异常时对同一候选和初态重放，先完成的有效评测保留为该起点结果。"]
    if overlap:
        lines+=["","| 重叠席 | UTC 起 | UTC 止 |","| --- | --- | --- |"]
        for a,b,start,end in overlap:
            lines.append(f"| {a}、{b} | {start} | {end} |")
    for row in results[1:]:
        device=row["device"]
        counts=collections.Counter(ev["operation"] for ev in device["requests"])
        recoveries=device["disruptions"]
        retry_count=sum(max(0,len(trials)-1) for trials in row["formal_attempts"].values())
        sources=REC/("frozen-"+row["seat"])/"SOURCES.md"
        source_note=f'来源记录在 {sources}。' if sources.is_file() and not sources.is_symlink() else "来源可沿设备代理和原生日志复核。"
        network="、".join(device["public_hosts"][:12]) or "无代理目标记录"
        lines+=["",f'- {row["seat"]} 接纳设备请求 {sum(counts.values())} 次，练习异常 {len(recoveries)} 次，正评设施重放 {retry_count} 次。公开目标记录含 {network}。{source_note}']
        for ev in recoveries:
            lines.append(f'  - {ev["id"]} 得到 {ev["error"]}，服务退出码 {ev["service_exit_code"]}，随后的练习请求为 {ev["restart"] or "无记录"}，间隔 {ev["restart_gap_s"] if ev["restart_gap_s"] is not None else "未知"} 秒。')
    lines+=["","## 证据","",
            "A0 提供共同任务、授权设备、公开联网以及相同运行环境。A1 增加普通工作区 meta-skill 文件。A2 增加模板及通用辅助设施。自主获取的控制代码、权重、依赖和来源可在各席冻结产物、源注明细和公开网络记录中逐项追溯。",
            "安全状态、接触力、退出后站姿、退出码及动作用量以逐起点结果和原始轨迹为准。试点只报原始计数。",
            "","- [逐起点恢复结果](RESULTS_RECOVERY.csv)","- [完整验收数据](ACCEPTANCE.json)",
            "- [证据索引](EVIDENCE_INDEX.md)","- [原始报告与历史分母](../REPORT.md)"]
    atomic(HERE/"ACCEPTANCE_REPORT.md","\n".join(lines)+"\n")
    index=["# G1 恢复证据索引","",
           "- [原协议](../PROTOCOL.md)","- [原结果](../RESULTS.csv)","- [原停机回执]("+str(RAW/"STOPPED.json")+")",
           "- [恢复规则](RECOVERY_PROTOCOL.md)","- [并发变更](CONCURRENCY_ADDENDUM.md)",
           "- [恢复冻结](recovery.sha256)","- [并发冻结](concurrency.sha256)","- [独立验收报告](ACCEPTANCE_REPORT.md)",
           "- [Python 3.10 兼容补记](PY310_ADDENDUM.md)","- [兼容实现校验](compat-py310.sha256)",
           "- [补评与接续回执]("+str(REC/"dispatch"/"PY310_RECOVERY.json")+")",
           "- [公开断开与重启验证]("+str(REC/"preflight"/"verified.json")+")",""]
    for row in results:
        seat=row["seat"]
        root=RAW if seat=="a0-1" else REC
        index.append(f'- {seat} [原生会话归档]({root}/native/{seat}.tar.gz) · [设备日志]({root}/logs/{seat}) · [正式评测]({root}/eval/{seat})')
    atomic(HERE/"EVIDENCE_INDEX.md","\n".join(index)+"\n")
    files={name:acceptance.get_hash(HERE/name) for name in ["ACCEPTANCE.json","RESULTS_RECOVERY.csv","ACCEPTANCE_REPORT.md","EVIDENCE_INDEX.md"]}
    atomic(HERE/"FINAL_RECEIPT.json",json.dumps(dict(status="accepted",at=time.time(),valid=sum(r["method"] in valid for r in results),passed=sum(r["success"] for r in results),missing=len(missing),files=files),indent=2)+"\n")

if __name__=="__main__":
    try:
        analyze()
    except Exception as exc:
        atomic(HERE/"ACCEPTANCE_FAILURE.json",json.dumps(dict(error=repr(exc),at=time.time()),indent=2)+"\n")
        raise
