# 最小三条件实验扩展草案：P01 + 桌面收纳

2026-12-17 · 设计草案。**2026-12-18 用户将原 6 席改为每任务每条件 3 席（共 18 席）；环境已冻结并已启动。** 正式执行协议见 [panda_minimal_20261218/PROTOCOL.md](../panda_minimal_20261218/PROTOCOL.md)，环境入口见 [README](../panda_minimal_20261218/README.md)，运行状态见 [RUN_STATUS.md](../panda_minimal_20261218/RUN_STATUS.md)。storage 的 VLA/RUA 基线状态见 [STATUS.md](STATUS.md)。

## 范围与成本

在 G1 三条件试点之外补充 2 个任务，每个任务 3 个冻结初态。沿用 A0（裸 Agent）、A1（＋meta-skill）、A2（＋辅助设施）三个条件；用户将原方案改为每条件每任务 **3 个新求解席**，共 **18 个新求解席**。每席的一个冻结候选在该任务的 3 个初态上各正式评估一次，共 54 次正式起点评估。

这是预算优先的探索性扩展：每条件每任务只有 1 个求解席，不能估计条件内方差；结果按任务、条件、初态逐格报告原始计数，不把它单独当作因果效应估计。

## 任务一：P01（LIBERO spatial task 0）

- 目标：`Pick the akita black bowl between the plate and the ramekin and place it on the plate`。
- 本体/环境：Franka Panda，`libero_spatial` task 0，OSC_POSE 20 Hz，正式上限 220 个物理步；沿用 core8 冻结场景和原谓词。
- 初态：索引 **2、3、4**，沿用 core8 已冻结的初态与哈希（`analysis/embodied_comparison_20261216/core8/frozen_conditions.json`）。
- 已有对照：这 3 个初态上 **V1 SmolVLA 1/3、R0 本地 RUA 变体 0/3**；R1 原版因接口不匹配缺测。直接复用已有结果，不重跑 VLA/RUA。
- 不复用 core8 已暂停的 O1/O2 初态 0、1 的结果。

## 任务二：storage_tidy_001（桌面收纳并盖盖）

- 目标：`帮我把桌上的物品收好，并盖上收纳盒。`
- 本体/环境：Franka Panda，7 件物品、1 个带铰链盖的收纳盒；沿用 `scenes/panda_storage_002` 的盒体、盖子、判据与评估器。
- 这是此前 OCE 已做过的 storage 任务族（`tasks/storage_001`–`storage_004`，同一目标）；旧运行使用旧预接条件，不作为本扩展的基线。
- 初态：现有 `storage_002` 场景只有一种固定布局，因此准备了 5 个同几何、同判据的候选初态；**OCE 三条件试点只用 state0/1/2**，VLA/RUA 的 5 席基线使用 state0..4：
  - `state0`：原 `storage_002` 布局；`state1`：物品整体绕桌面中心旋转 +20°；`state2`：旋转 -20°；
  - `state3`：旋转 -10°；`state4`：旋转 +40°。
  - 收纳盒、盖子、物品几何和评估器不变。已静态验证：5 个初态的物品都在桌面上、在盒外，盖子初始开角 1.9 rad，无物品与盒体/物品间初始接触。模型与验证记录见 [INITIAL_STATES.json](../../scenes/panda_storage_tidy_001/INITIAL_STATES.json)。
- 原无现成 VLA/RUA 同任务基线；按用户授权，在 lihe 补现役 VLA（V2/V3/V6）与 RUA（R1/R2）各 5 席基线：VLA 15 席已完成（0/15 成功，全部 wall_budget FAIL，见 [STATUS.md](STATUS.md)），RUA 尚未启动、待用户确认。该基线与 P01 的 V1/R0 结果分开报告。

## 条件与运行设置

- A0/A1/A2 的求解环境定义沿用 G1 试点：A0 只给任务、授权设备、公共工具/网络；A1 加独立冻结的通用 `META_SKILL.md`；A2 再加 G1 试点的通用辅助设施模板。三条件开放联网。
- 模型与预算默认沿用 G1 试点（`gpt-6.2-sol/high/default`、每席 3300 秒）；如需改动，应在冻结前统一写明。
- 每个求解席一个新线程、一个独立工作区、一个独立仿真域；提交冻结后关闭求解端，研究端在 3 个初态各正式重放一次。
- 正式评估沿用原任务判据：P01 为 LIBERO 原 `On(akita_black_bowl_1, plate_1)` 谓词；storage 为原 `storage_002` 评估器（全部物品在闭合容积内、盖板稳定闭合等）。
- 主结果按席报告 3 个初态是否全部严格通过；同时报告逐初态结果、报告语义复核和失败原因。

## 尚未完成（冻结前）

1. 已搭建（2026-12-18）：Panda/storage 的 A0/A1/A2 最小入口、十八席工作区与预检；已按用户授权启动（见新协议）。
2. 冻结协议、模板、初始状态和判据的 SHA-256；当前 [TASKS.json](TASKS.json) 和 storage 初态都是候选，不是已冻结结果。
3. 明确是否完全沿用 G1 的模型/预算与 A2 模板；本草案默认沿用。
4. VLA/RUA 基线：VLA 15 席已完成（0/15 成功，全部 wall_budget FAIL，尚未纳入证据主表/论文复核）；RUA 尚未启动，仍需 storage 公共 seat 和 R1/R2 适配。

当前 OCE 18 席已启动（环境已冻结，见 [RUN_STATUS.md](../panda_minimal_20261218/RUN_STATUS.md)）；storage VLA 15 席已完成（见 [STATUS.md](STATUS.md)），RUA 未启动；未改变 G1 的任何冻结记录或结果。
