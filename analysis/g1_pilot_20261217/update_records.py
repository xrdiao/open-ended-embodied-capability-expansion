#!/usr/bin/env python3
import csv
import hashlib
from pathlib import Path

REPO = Path('/home/sysu/atest/franka_agent_trial')


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def replace_once(text, old, new):
    count = text.count(old)
    if count != 1:
        raise SystemExit('expected exactly one occurrence, got %d for: %r' % (count, old[:120]))
    return text.replace(old, new, 1)


def update_text(path, replacements):
    p = REPO / path
    text = p.read_text(encoding='utf-8')
    for old, new in replacements:
        text = replace_once(text, old, new)
    p.write_text(text, encoding='utf-8', newline='\n')


# --- evidence master rows -------------------------------------------------
evidence_rows = [
    {
        'id': 'E37',
        'claim': '同场最小自主条件;任务完成;对照基线',
        'task': 'G1 仰卧起身、退出后保持 3 s（最小消融 A0）',
        'robot': 'Unitree G1 29 DoF',
        'condition': 'G1 三条件试点 A0：裸 Agent，任务+授权设备+公开网络；3 个目标席；恢复期由用户授权并发 2',
        'model': 'Codex gpt-6.2-sol/high/standard',
        'result': '3/3 双起点严格通过（a0-1、a0-2、a0-3）；A0 目标席 3/3 有效',
        'human_provided': 'G1 型号与任务、sysu 授权设备、空白工作区、公共依赖环境、开放联网、隔离域、3300 s 预算、冻结验收；A0/A1 instructionSources=[]',
        'agent_acquired': '各席自行搜索/获取公开控制器、权重和依赖并编写控制程序；来源与提交见各冻结候选 SOURCES.md 及原生网络记录',
        'verification': '原 Z13 评分器离线重放 S/H 两起点；独立验收复算；9 席报告语义复核一致（a0-1 沿用 v1 复核）',
        'source': 'analysis/g1_pilot_20261217/FINAL_RESULTS.md',
        'receipt': 'analysis/g1_pilot_20261217/FINAL_START_RESULTS.csv;analysis/g1_pilot_20261217/recovery-v1/ACCEPTANCE.json',
        'boundary': '仅 G1 仿真；单任务、两冻结起点、每条件 3 席；A0/A1/A2 差异不能作因果或统计推断；全部安全状态 NOT_FULLY_EVALUATED',
        'checked': 'raw',
    },
    {
        'id': 'E38',
        'claim': '同场最小自主条件;任务完成;失败例',
        'task': 'G1 仰卧起身、退出后保持 3 s（最小消融 A1）',
        'robot': 'Unitree G1 29 DoF',
        'condition': 'G1 三条件试点 A1：A0+冻结 META_SKILL.md；3 个目标席；原 a1-1 设施缺测单列，替代 a1-1-r1 计入',
        'model': 'Codex gpt-6.2-sol/high/standard',
        'result': '有效 3 席中 2/3 双起点严格通过（a1-2、a1-3）；a1-1-r1 双起点失败（站立均 0 s，S/H 最大骨盆高度约 0.430/0.411 m）；原 a1-1 练习 SIGSEGV 未进正式',
        'human_provided': 'A0 条件 + 独立冻结 META_SKILL.md（普通工作区文件按需读取，不注入系统/开发者指令）',
        'agent_acquired': '各席自行获取公开控制器、权重与依赖并写控制程序；a1-1-r1 在练习服务断开后同席重启并继续，最终仍双起点失败',
        'verification': '原 Z13 评分器 S/H 两起点；独立验收；公开复验与最终报告复核一致；设备回执与原始轨迹',
        'source': 'analysis/g1_pilot_20261217/FINAL_RESULTS.md',
        'receipt': 'analysis/g1_pilot_20261217/FINAL_START_RESULTS.csv;analysis/g1_pilot_20261217/recovery-v1/ACCEPTANCE.json',
        'boundary': 'a1-1-r1 为方法未交付非设施中断；原 a1-1 SIGSEGV 设施缺测单列；每条件 3 席不能判断 meta-skill 作用；安全状态 NOT_FULLY_EVALUATED',
        'checked': 'raw',
    },
    {
        'id': 'E39',
        'claim': '同场最小自主条件;任务完成;对照基线',
        'task': 'G1 仰卧起身、退出后保持 3 s（最小消融 A2）',
        'robot': 'Unitree G1 29 DoF',
        'condition': 'G1 三条件试点 A2：A1+template AGENTS.md、通用 capability-acquisition、robot-skill-runtime、robot-task-harness、能力索引、update_index.py、schema、cap、env.sh、独立 artifact_store 与链接、work/、evidence/；3 个目标席',
        'model': 'Codex gpt-6.2-sol/high/standard',
        'result': '3/3 双起点严格通过（a2-1、a2-2、a2-3）',
        'human_provided': 'A1 条件 + 上述通用辅助设施与模板；各席独立冷启动的 artifact_store/记录目录；框架未提供起身程序、模型或控制器',
        'agent_acquired': '各席自行获取公开控制器、权重与依赖；A2 使用并维护辅助设施、写控制程序（具体调用见冻结候选与记录）',
        'verification': '原 Z13 评分器离线重放 S/H 两起点；独立验收复算；报告语义复核一致',
        'source': 'analysis/g1_pilot_20261217/FINAL_RESULTS.md',
        'receipt': 'analysis/g1_pilot_20261217/FINAL_START_RESULTS.csv;analysis/g1_pilot_20261217/recovery-v1/ACCEPTANCE.json',
        'boundary': '仅 G1 仿真；单任务、两冻结起点、每条件 3 席；A0/A1/A2 差异不能作因果或统计推断；全部安全状态 NOT_FULLY_EVALUATED',
        'checked': 'raw',
    },
]

master = REPO / 'analysis' / 'evidence_master.csv'
with open(master, 'r', encoding='utf-8', newline='') as f:
    reader = csv.DictReader(f)
    existing_ids = [r['id'] for r in reader]
if 'E37' in existing_ids:
    raise SystemExit('E37 already present; refusing duplicate append')
with open(master, 'a', encoding='utf-8', newline='') as f:
    writer = csv.DictWriter(f, fieldnames=['id', 'claim', 'task', 'robot', 'condition', 'model', 'result', 'human_provided', 'agent_acquired', 'verification', 'source', 'receipt', 'boundary', 'checked'], lineterminator='\r\n')
    writer.writerows(evidence_rows)

# --- source hashes --------------------------------------------------------
paths = {
    'report': 'analysis/g1_pilot_20261217/FINAL_RESULTS.md',
    'starts': 'analysis/g1_pilot_20261217/FINAL_START_RESULTS.csv',
    'acceptance': 'analysis/g1_pilot_20261217/recovery-v1/ACCEPTANCE.json',
}
hashes = {key: sha256(REPO / rel) for key, rel in paths.items()}
source_rows = []
for evidence_id in ('E37', 'E38', 'E39'):
    source_rows.append({'evidence_id': evidence_id, 'role': 'report', 'path': paths['report'], 'sha256': hashes['report']})
    source_rows.append({'evidence_id': evidence_id, 'role': 'receipt', 'path': paths['starts'], 'sha256': hashes['starts']})
    source_rows.append({'evidence_id': evidence_id, 'role': 'receipt', 'path': paths['acceptance'], 'sha256': hashes['acceptance']})

sources = REPO / 'analysis' / 'evidence_sources.csv'
with open(sources, 'r', encoding='utf-8', newline='') as f:
    source_ids = {r['evidence_id'] for r in csv.DictReader(f)}
if 'E37' in source_ids:
    raise SystemExit('E37 already present in evidence_sources; refusing duplicate append')
with open(sources, 'a', encoding='utf-8', newline='') as f:
    writer = csv.DictWriter(f, fieldnames=['evidence_id', 'role', 'path', 'sha256'], lineterminator='\r\n')
    writer.writerows(source_rows)

# --- docs -----------------------------------------------------------------
update_text('docs/EVIDENCE.md', [
    ('2026-12-17 已逐行回链原始/审计结果：36 行中 29 行主要数字从原始结果文件、评估结果或汇总回执重读/重算（checked=raw）',
     '2026-12-17 已逐行回链原始/审计结果：39 行中 32 行主要数字从原始结果文件、评估结果或汇总回执重读/重算（checked=raw）'),
    ('| id | 证据编号，E01–E36；只追加，不覆盖旧行 |',
     '| id | 证据编号，E01–E39；只追加，不覆盖旧行 |'),
    ('| 同场最小自主条件 | E26；历史证据 E24、E25 | 核心批 O1/O2 有效 16、交付 7，但未加载框架；总结果按裸 Codex/最小自主条件单列 | 把 E26 当作完整 OCE 成功率；把历史预接交付与冷启动混合 |',
     '| 同场最小自主条件 | E26；历史证据 E24、E25 | 核心批 O1/O2 有效 16、交付 7，但未加载框架；总结果按裸 Codex/最小自主条件单列 | 把 E26 当作完整 OCE 成功率；把历史预接交付与冷启动混合 |\n| G1 三条件最小消融 | E37–E39 | 同一 G1 任务、两个冻结起点：A0 3/3、A1 2/3、A2 3/3；9 有效席 8 过 1 败；报告复核全一致 | 条件间存在因果差异；meta-skill 或辅助设施有效/无效；统计显著；其他任务/本体/真机 |'),
    ('- **G1 起身/保持**：Z10 X 两起点 4.522/9.798 s，末态再倒；K 4.880/4.876 s，末态不稳定；J（同线程）退出后 4.500/4.502 s；Z11 A/B 各两种起点均通过，退出后 4.504 s。',
     '- **G1 起身/保持**：Z10 X 两起点 4.522/9.798 s，末态再倒；K 4.880/4.876 s，末态不稳定；J（同线程）退出后 4.500/4.502 s；Z11 A/B 各两种起点均通过，退出后 4.504 s。\n- **G1 三条件最小消融（2026-12-17）**：A0 3/3、A1 2/3、A2 3/3 双起点严格通过；9 有效席 8 过 1 败，唯一方法失败为 a1-1-r1（双起点站立均 0 s，最大骨盆高度约 0.43/0.41 m）；原 A1-1 练习 SIGSEGV 设施缺测单列；18 个正式起点全部 `NOT_FULLY_EVALUATED`。单任务、两起点、每条件 3 席，不能外推条件效应。'),
    ('- **本轮修正**',
     '- **G1（2026-12-17）**：从 `recovery-v1/ACCEPTANCE.json` 与 18 个正式 `result.json` 逐字段比对，9 个有效席的 18 个起点全部一致；A0 3/3、A1 2/3、A2 3/3，8 过 1 败；原 A1-1 SIGSEGV 设施中断单列；a1-1-r1 双起点失败，公开报告复核为 consistent。\n- **本轮修正**'),
    ('1. **同场有效 OCE 列缺失**：核心批 O1/O2 未加载框架；需要的最小自主/＋meta-skill/＋辅助设施对照尚未跑齐（E26）。',
     '1. **核心八项同场有效 OCE 列缺失**：核心批 O1/O2 未加载框架；G1 三条件最小消融已提供 A0/A1/A2 的 9 个有效席（E37–E39），但只覆盖单任务/两起点，尚未满足目标 2 的 2–3 任务×5 初态、联网/断网配对与固定方法基线。'),
    ('2. **meta-skill 核心变量未单独检验**：旧框架把 AGENTS.md、META_SKILL、通用技能与 cap 捆绑；Z13 等历史空白会话甚至没有 meta-skill。',
     '2. **meta-skill/辅助设施效应样本不足**：旧框架把 AGENTS.md、META_SKILL、通用技能与 cap 捆绑；G1 试点用 A0/A1/A2 拆开，但每条件仅 3 席、单任务，A0 3/3、A1 2/3、A2 3/3 的差异不能归因。'),
    ('- **未覆盖**：E36 未独立复核；E18–E21 未逐例重哈希原始评估目录（使用 review.csv/final-check.txt）；E25 历史逐项仅核对注册表来源哈希与汇总，未重读全部原报告。',
     '- **未覆盖**：E36 未独立复核；E18–E21 未逐例重哈希原始评估目录（使用 review.csv/final-check.txt）；E25 历史逐项仅核对注册表来源哈希与汇总，未重读全部原报告；G1 原 A1-1 设施崩溃仅核对原始报告与日志，未重做根因分析；a1-1-r1 失败仅核对公开报告与正式结果，未逐行审读其控制代码。'),
])

update_text('docs/GOALS.md', [
    ('2026-12-17：目标 1 已完成（[EVIDENCE.md](EVIDENCE.md)、[evidence_master.csv](../analysis/evidence_master.csv)、[evidence_sources.csv](../analysis/evidence_sources.csv)，逐行回执与哈希复核）；目标 2–6 待用户决定/授权。',
     '2026-12-17：目标 1 已完成（[EVIDENCE.md](EVIDENCE.md)、[evidence_master.csv](../analysis/evidence_master.csv)、[evidence_sources.csv](../analysis/evidence_sources.csv)，逐行回执与哈希复核）；目标 2 的 G1 三条件最小消融试点已完成（9 有效席、8 过 1 败，见 [G1 最终结果](../analysis/g1_pilot_20261217/FINAL_RESULTS.md)），但尚未覆盖 2–3 任务×5 初态、联网/断网配对与固定方法基线；目标 3–6 待用户决定/授权。'),
    ('- 完成标准：冻结协议与初态哈希；条件差异单一可辨；逐例回执与独立审计；不触发额外自动派单。\n\n### 3. 独立评分',
     '- 完成标准：冻结协议与初态哈希；条件差异单一可辨；逐例回执与独立审计；不触发额外自动派单。\n\n完成情况（2026-12-17）：G1 试点已完成 1 个任务、2 个冻结起点、三条件各 3 个目标席；9 个有效正式席中 8 席双起点通过（A0 3/3、A1 2/3、A2 3/3），1 席方法失败（a1-1-r1）；原 A1-1 设施中断单列，替代席计入。该规模低于本目标原定的 2–3 任务×5 初态与配对/基线要求，且每条件仅 3 席，不能据此判断条件效应。\n\n### 3. 独立评分'),
])

update_text('HANDOFF.md', [
    ('暂停原文与核对入口在 lihe `/home/lihe/atest/oce-core8-20261216/channel/lihe-local/receipts/USER_PAUSED.json`，lihe 入口为该目录 `DELIVERY.md`。',
     '暂停原文与核对入口在 lihe `/home/lihe/atest/oce-core8-20261216/channel/lihe-local/receipts/USER_PAUSED.json`，lihe 入口为该目录 `DELIVERY.md`。\n- G1 三条件最小消融（2026-12-17）已完成：9 个有效正式席中 8 席双起点通过（A0 3/3、A1 2/3、A2 3/3），仅 a1-1-r1 双起点失败；原 A1-1 设施缺测单列。无在途 G1 进程。详见 [G1 最终结果](analysis/g1_pilot_20261217/FINAL_RESULTS.md)。'),
    ('训练组示教量少（ACT 6 条、DP 6–7 条、1000 更新），只代表该投入；原版 R1/ROSClaw 缺测，GR00T/R5 未测。详见 [core8 报告](analysis/embodied_comparison_20261216/core8/REPORT.md)。',
     '训练组示教量少（ACT 6 条、DP 6–7 条、1000 更新），只代表该投入；原版 R1/ROSClaw 缺测，GR00T/R5 未测。详见 [core8 报告](analysis/embodied_comparison_20261216/core8/REPORT.md)。\n- **G1 三条件最小消融（2026-12-17）**：同一任务和冻结初态、每条件 3 个目标席。A0 裸 Agent 3/3、A1 加 meta-skill 2/3（原 A1-1 设施缺测单列，替代 a1-1-r1 双起点失败）、A2 加辅助设施 3/3；9 个有效席 8 席双起点严格通过。全部 `safety_status=NOT_FULLY_EVALUATED`，且只有一个任务/两个起点，不能据此判定条件间因果差异（[G1 最终结果](analysis/g1_pilot_20261217/FINAL_RESULTS.md)）。'),
    ('按 [当前目标](docs/GOALS.md) 顺序：先整理现有证据成可复核主表；再做最小因果消融（裸 Agent / ＋meta-skill / ＋辅助设施，联网/断网配对，同预算基线）与独立评分；最后做新本体、技能再开发、真机；论文按新口径改写。**任何被暂停的正式实验恢复前都需要用户明确授权**；本次整理不触发运行。',
     '按 [当前目标](docs/GOALS.md) 顺序：目标 1 的证据主表已完成；G1 三条件最小消融已跑完并归档（见 [G1 最终结果](analysis/g1_pilot_20261217/FINAL_RESULTS.md)），但目标 2 仍需扩展到 2–3 任务×5 初态、联网/断网配对与固定方法/示教量基线，之后再补独立评分、新本体、技能再开发、真机与论文改写。**任何被暂停的正式实验恢复前都需要用户明确授权**；本次整理不触发运行。'),
])

update_text('README.md', [
    ('- [OCE 历史证据](analysis/embodied_comparison_20261216/oce_results.csv)（单列，不进同场对比）。',
     '- [OCE 历史证据](analysis/embodied_comparison_20261216/oce_results.csv)（单列，不进同场对比）。\n- [G1 三条件最小消融结果（2026-12-17）](analysis/g1_pilot_20261217/FINAL_RESULTS.md)：A0 3/3、A1 2/3、A2 3/3；9 有效席 8 过 1 败，单任务/小样本，仅报原始计数。'),
])

print('updated evidence rows and docs')
print('new files:', {k: sha256(REPO / v) for k, v in paths.items()})
