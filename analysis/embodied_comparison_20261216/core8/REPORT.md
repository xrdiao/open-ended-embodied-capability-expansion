# OCE 核心批同场实验 · 当前报告

2026-12-17 整理。核心八项 O1/O2 自 2026-12-16 08:18 UTC 用户暂停，当前不运行。状态与恢复条件见 [STATUS.md](STATUS.md)；历史详细报告见 [history/REPORT-2026-12-16.md](history/REPORT-2026-12-16.md)。

## 当前结论

- 本批 O1/O2 的运行启动器未加载 OCE 框架：求解端没有 AGENTS.md、META_SKILL、通用技能和 cap，工作区说明被禁止加载。按 2026-12-17 口径，这些结果单列为“裸 Codex / 最小自主条件”（旧称“未加载框架的 Codex”），不作为“完整 OCE”主结果；同场表目前没有有效的完整 OCE 列。
- 面向主张（只给型号、任务、通道）的存在性证据主要来自历史仿真批次：Z13（空白联网 3/3 严格通过 vs 空白断网 0/4，三个独立会话自主获取并适配 WBC-MJLab）、Z12（Create 2 空白断网成功）、Z9/Z10、Z11、E7/E8、G1 托底搬箱、TurtleBot3 使能。详见 [OCE 实验报告](../../../OCE-Experiment-Report.md)。
- 本文件只汇总本批冻结、复用与已核验对照；完整原始记录、逐席轨迹与审计仍在 results/、channel/、audit/、receipts/，不因文档整理而删改。

## 冻结与复用

- 8 项任务 40 个正式初态已汇总并校验（[frozen_conditions.json](frozen_conditions.json)、[frozen_conditions.sha256](frozen_conditions.sha256)）。
- Panda 10 个正式条件（P01/P02 各 5）已物理冻结；P01/P02 原四例的 V1、R0、O3 复用条件来自旧批，方法和条件未变（[panda_cases.csv](panda_cases.csv)、[panda-pairing.json](panda-pairing.json)）。
- 复用规则：同一方法、同条件、同冻结初态才复用；历史 OCE 交付（预接接口/技能库/继承产物）只作历史证据，不进同场主表。

## 已核验的对照结果

- Panda 10 条件：V1 SmolVLA 6/10（P01 3/5、P02 3/5）；R0 本地 RUA 变体 0/10；O3 受限组仅历史 1/4。V1/R0 新增 12 条正式轨迹完成，并对 12 条轨迹 1,545 个控制动作独立回放（公开八维状态逐步最大绝对误差 0，见 audit/）。
- R1 原版 OpenRUA：10 条件登记为接口不匹配缺测（[R1_ORIGINAL.md](R1_ORIGINAL.md)）。
- A05：V9 ACT 冻结权重迁移 0/5；ACT 逐任务训练 0/5（6 条成功示教、1000 次更新、135.8 秒、GPU 峰值 3731 MiB，正式每例 1800 步）。
- P08：Diffusion Policy 0/5（6 条示教、1000 更新、每例 1400 步）；C2 Code as Policies 0/5（五例开局后主动结束，0 控制步）。
- X02：Diffusion Policy 0/5（7 条示教、1000 更新、每例 2000 步）；C2 有效 0/1（五例开局中仅一例有真实控制，逐例见 adapted_results.csv）。
- T03/Q03：ROSClaw 兼容组各 0/5；原版 ROSClaw 因接口不匹配缺测（[M1-SPLIT.md](locomotion/baselines/M1-SPLIT.md)）。
- V8 GR00T N1.6 与 R5 Uni-Robot-Agent Hybrid GR00T：未测（权重与适配记录见 locomotion/baselines/weight-availability/）。
- 训练组示教量少，结果只代表该投入；不据此宣称“VLA 全面失败”。

## 台账与边界

- 核心批 O1/O2 暂停时：原计划 80（O1 40/O2 40）；有效 16（9/7）；交付 7（4/3）；有效未交付 9；未进正式 9；设施缺测 6；未派发 49。
- 过程安全未进入判分或分母；审批拦截、中继取消、GPU/序列化故障按设施事件单独留档，不计方法失败。
- 无真机；无模型冻结后新本体留出；叠衣服无独立评分。
- 逐例数据以 [oce_seats.csv](oce_seats.csv)、[oce_denominators.csv](oce_denominators.csv)、[ledger.csv](ledger.csv)、[side_by_side.csv](side_by_side.csv) 及原始 receipts 为准；旧版叙述见 [历史报告](history/REPORT-2026-12-16.md)。
