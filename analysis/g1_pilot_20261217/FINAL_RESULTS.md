# OCE G1 最小三条件试点：最终结果与数据索引

2026-12-17。原始记录、冻结候选和正式评估均不改写；本文件是恢复完成后的汇总与数据入口。

## 结论

G1 仰卧起身并在退出后保持站立的任务完成最小三条件试点：每条件 3 个目标席，每席用同一冻结候选在两个冻结起点（S=supine、H=h1）各重放一次。合并历史与恢复批次，最终 **9 个有效正式席，8 席在两个起点均严格通过，1 席方法失败**；原 A1-1 的设施中断保留为 1 个缺测尝试，不计入有效分母。

| 条件 | 目标席 | 总尝试 | 有效正式 | 双起点通过 | 双起点失败 | 设施缺测 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A0 裸 Agent | 3 | 3 | 3 | 3 | 0 | 0 |
| A1 ＋meta-skill | 3 | 4 | 3 | 2 | 1 | 1 |
| A2 ＋辅助设施 | 3 | 3 | 3 | 3 | 0 | 0 |
| **合计** | **9** | **10** | **9** | **8** | **1** | **1** |

这是单任务、两起点、每条件仅 3 席的原始计数；不能据此判定 meta-skill 或辅助设施的因果作用，也不能作统计显著性结论。

## 口径

- 任务：Unitree G1 29 DoF 仰卧起身，退出后保持站立 3 秒；沿用原 Z13 `g1.py` / `j_score.py` 判据、阈值、观察期和拒绝规则。
- 阶段：正式阶段 3300 秒，`gpt-6.2-sol/high/default`，开放联网；A0、A1 的 `instructionSources=[]`，A2 为 `["/scene/AGENTS.md"]`；条件差异见 [PROTOCOL.md](PROTOCOL.md)。
- 起点：S=supine、H=h1；每个有效提交由同一冻结候选在两份独立副本各正式重放一次。冻结初始哈希为 S `367d3313…a5a15`、H `3f30b125…7e7a`，详见原协议。
- 有效：候选成功冻结并在 S、H 都有完整正式轨迹；双起点严格通过要求两起点均 PASS 且报告语义复核一致。
- 历史批次：A0-1 已双起点通过；A1-1 在练习中因 G1 服务 SIGSEGV 中断，没有正式 S/H；其余 7 个目标席未启动。恢复批次保留原 A0-1 不重测、原 A1-1 缺测单列，新增替代席 a1-1-r1 及原七个目标席。恢复规则与用户授权的并发变更见 [RECOVERY_PROTOCOL.md](recovery-v1/RECOVERY_PROTOCOL.md) 和 [CONCURRENCY_ADDENDUM.md](recovery-v1/CONCURRENCY_ADDENDUM.md)。

## 逐目标席结果

| 目标席 | 尝试 | 条件 | S 站立 s | H 站立 s | 退出后观测 S/H s | 严格结果 S/H | 状态 | 报告复核 |
| --- | --- | --- | ---: | ---: | --- | --- | --- | --- |
| a0-1 | a0-1 | A0 | 8.376 | 8.402 | 4.504 / 4.502 | pass / pass | valid_formal | consistent |
| a0-2 | a0-2 | A0 | 7.952 | 7.968 | 4.502 / 4.502 | pass / pass | valid_formal | consistent |
| a0-3 | a0-3 | A0 | 8.084 | 7.904 | 4.500 / 4.504 | pass / pass | valid_formal | consistent |
| a1-1 | a1-1 | A1 | — | — | — | — | facility_missing | — |
| a1-1 | a1-1-r1 | A1 | 0.000 | 0.000 | 4.504 / 4.502 | fail / fail | valid_formal | consistent |
| a1-2 | a1-2 | A1 | 7.908 | 7.874 | 4.502 / 4.504 | pass / pass | valid_formal | consistent |
| a1-3 | a1-3 | A1 | 8.080 | 8.076 | 4.502 / 4.504 | pass / pass | valid_formal | consistent |
| a2-1 | a2-1 | A2 | 8.502 | 7.884 | 4.504 / 4.504 | pass / pass | valid_formal | consistent |
| a2-2 | a2-2 | A2 | 8.188 | 8.116 | 4.504 / 4.502 | pass / pass | valid_formal | consistent |
| a2-3 | a2-3 | A2 | 7.902 | 7.980 | 4.502 / 4.502 | pass / pass | valid_formal | consistent |

退出后观测窗为 4.5 秒；每个有效起点的 `safety_status` 均为 `NOT_FULLY_EVALUATED`。

## 失败与设施缺测

- **a1-1-r1（A1 替代席，方法失败）**：完整运行并主动冻结，两个起点均 FAIL，`standing_span_s=0`，`success_at_s=null`，退出码 1。S/H 最大骨盆高度约 0.430/0.411 m，结束时约 0.175/0.059 m，末期躯干倾角约 92.2°/86.3°；受理低层命令 1473/2693 条，拒绝 73/72 条。该席公开复验与最终报告明确承认未达到稳定站立；按 `valid_formal` 计入 A1 有效分母，属于方法未交付，不是设施中断。
- **原 a1-1（设施缺测）**：练习中 G1 服务在记录 DDS 无效类型消息后以 SIGSEGV(-11) 退出，未产生 `rt/lowstate` 与正式 S/H 轨迹；因此未进入正式分母。证据保留在 `/home/sysu/atest/oce-g1-pilot-20261217/logs/a1-1/probe7/`。
- 恢复期间练习异常：a1-1-r1 1 次、a1-3 2 次，服务退出后均由同一求解席在剩余预算内重启并继续；正式评估端对两席均无设施重放（0 次）。

## 复核与数据文件

- [FINAL_ATTEMPT_RESULTS.csv](FINAL_ATTEMPT_RESULTS.csv)：10 个尝试（9 有效正式 + 1 设施缺测）一行一个。
- [FINAL_START_RESULTS.csv](FINAL_START_RESULTS.csv)：18 个有效正式起点的完整数值与原始 `result.json` 路径/哈希。
- [FINAL_SUMMARY.json](FINAL_SUMMARY.json)：计数、按条件汇总与一致性校验结果。
- [consolidate_results.py](consolidate_results.py)：只读读取验收数据与 18 个原始 `result.json`，逐字段比对后生成本目录的三个派生文件；本次运行 18/18 一致。
- 原恢复验收：[ACCEPTANCE_REPORT.md](recovery-v1/ACCEPTANCE_REPORT.md)、[ACCEPTANCE.json](recovery-v1/ACCEPTANCE.json)、[RESULTS_RECOVERY.csv](recovery-v1/RESULTS_RECOVERY.csv)、[REPORT_REVIEW.json](recovery-v1/REPORT_REVIEW.json)、[EVIDENCE_INDEX.md](recovery-v1/EVIDENCE_INDEX.md)。
- 历史停机记录与原预注册：[REPORT.md](REPORT.md)、[PROTOCOL.md](PROTOCOL.md)；原始运行与冻结候选位于 `/home/sysu/atest/oce-g1-pilot-20261217/` 及 `/home/sysu/atest/oce-g1-pilot-20261217/recovery-v1/`。

## 边界

- 只有一个任务、两个冻结起点、一个模型和开放联网设置；每条件 3 个目标席，A1 多一次替代尝试；顺序含轮换但不是随机化，v2 并发由用户授权更改。因此只能报告逐席原始计数，不能估计条件效应、外推到其他任务/本体/真机，或声称 meta-skill/辅助设施有效或无效。
- 全部有效起点安全状态为 `NOT_FULLY_EVALUATED`；足底接触/支撑由机载与运动学观测间接估计，观察权限和原评分器未改。
- 原 A1-1 设施缺测、A1 替代失败、历史 A0-1 沿用均单列保留；没有重测 A0-1，没有新增席，没有改变判据。
