#!/usr/bin/env python3
"""Summarize three groups by their four frozen conditions."""
import argparse
import json
from pathlib import Path

CASES = [
    ("libero_spatial", 0, 220), ("libero_spatial", 1, 220),
    ("libero_object", 0, 280), ("libero_object", 1, 280),
]
KEYS = ("language", "init_file_state_sha256", "fixed_state_sha256", "start_state_sha256",
        "initial_images", "initial_robot_state", "physics", "physical_budget")
parser = argparse.ArgumentParser()
parser.add_argument("--vla", type=Path, default=Path("results/vla"))
parser.add_argument("--rua", type=Path, default=Path("results/rua"))
parser.add_argument("--peer", type=Path, default=Path("results/peer"))
args = parser.parse_args()
groups = {"SmolVLA": args.vla, "本地 RUA 变体": args.rua, "OCE 通用 Agent": args.peer}
scores = {key: [] for key in groups}


def display(row):
    if row is None:
        return "缺测，未归档"
    if row.get("status") != "complete":
        return f"缺测，{row.get('status', '未知')}"
    outcome = "成功" if row["success"] else "失败"
    return f"{outcome}，{row['physical_steps']} 步，{row['decisions']} 次，{row['wall_seconds']:.1f}s"


print("# 同场逐例结果\n")
print("每个结果给出实际物理步、策略决策和评估进程壁钟秒。空缺单列。")
print("模型服务启动时间和求解进程的原生计量见相关日志。\n")
print("| 场景与初态 | 物理步上限 | SmolVLA | 本地 RUA 变体 | OCE 通用 Agent | 配对 |")
print("| --- | ---: | --- | --- | --- | --- |")
mismatches = 0
for suite, init, budget in CASES:
    name = f"{suite}-0-{init}"
    rows = {}
    for method, base in groups.items():
        path = base / name / "result.json"
        rows[method] = json.loads(path.read_text()) if path.is_file() else None
    comparable = [r for r in rows.values() if r is not None and r.get("status") == "complete"]
    bad = [k for k in KEYS if len(comparable) >= 2 and any(
        k not in r or r[k] != comparable[0].get(k) for r in comparable
    )]
    if comparable and any(r["physical_budget"] != budget for r in comparable):
        bad.append("上限与冻结协议不一致")
    mismatches += bool(bad)
    pair = "一致" if len(comparable) >= 2 else "待配对"
    if bad:
        pair = "不一致，" + "、".join(bad)
    for method, row in rows.items():
        if row and row.get("status") == "complete" and not bad:
            scores[method].append(row)
    print(f"| {name} | {budget} | " + " | ".join(display(row) for row in rows.values()) + f" | {pair} |")

print("\n## 分母\n")
for name, rows in scores.items():
    total = len(rows)
    wins = sum(r["success"] for r in rows)
    score = f"{wins}/{total}（{100 * wins / total:.0f}%）" if total else "无有效分母"
    spent = sum(r["wall_seconds"] for r in rows)
    print(f"- {name}，计划 4，计入 {total}，成功 {score}，合计 {spent:.1f} 壁钟秒。")
raise SystemExit(int(bool(mismatches)))
