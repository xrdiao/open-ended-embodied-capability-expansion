# Panda P01 and storage evaluation results


## Storage 事后抓取能力重评

按持续抬起判定，A0 第一席 state0、state1 改记成功，A0 2/9，A1 0/6，A2 0/9，有效合计 2/24，含设施中断席 2/27。原严格收纳结果单列。
逐件相对初始中心抬高至少 4 cm，连续采样跨度至少 0.5 仿真秒，排除记录到容器支撑、桌面或盒底接触的样本。七件各达标一次即通过，不要求搬入或闭盖。轨迹代理指标不直接验证夹指接触。时长 0.25 秒仍为两次，1 秒仅 state0。详见 LIFT_RESULTS.json 和 score_lifts.py。

## OCE 十八席

- P01 9 席（A0/A1/A2 × 3）全部完成并关闭；3 个正式起点（2/3/4）共 27 次：20 通过、5 任务失败、2 设施 INFRA。A0 7/9、A1 6/9（6/8 valid）、A2 7/9（7/8 valid）；严格席 A0 1/3、A1 0/3、A2 2/3；5 个任务失败均在起点 2。2 个 INFRA 在起点 4（p01-a1-1、p01-a2-1，rc=125）。
- storage 9 席（A0/A1/A2 × 3）全部完成；原严格收纳判据下 state0–2 共 27 次全部失败。storage-a1-1 在修复旧 coordinator 兼容问题时被 systemctl stop 误杀，按设施中断单列；valid 0/24，含 A1-1 为 0/27。

## storage VLA / RUA 基线

- VLA：V2/V3/V6 × 5 初态 = 15 席，0/15，全部 wall-budget。来源 lihe `storage-vla-rua-20261217`。
- RUA：R1 OpenRUA、R2 Uni-Robot-Agent（Qwen3.8-Flash-Next）× 5 初态 = 10 席，0/10，全部 agent_finish（1200 s）。来源 lihe `rua-storage-20261218`；归档 `review-20261218/rua_storage/`。
- 共享 state0–2 配对：OCE 0/24 valid、VLA 0/9、RUA 0/6；完整配对为零结果。

## 历史 storage 成功（不是本批）

- `storage_001`（`panda_storage_001` 场景）formal 第二次 7/7、撤臂后稳定闭盖 4.94 s；第一次 0/7；有 35 包共享能力库。
- `storage_004`（`panda_storage_002` 场景）一次 earlier formal 7/7 且稳定闭盖；但它不是最终交付版，且其他七件 run 为 4–6/7；工作区为续接的已积累 workspace。
- 本批 A0/A1/A2 每席全新工作区、无历史库；当前评估要求七件全部在 closed volume 内，若干席虽稳定关盖但仍有 1–2 件在外。证据见 `OCE-Evidence-Review.zip` 的 `review-20261218/storage_history/` 与论文 Appendix E。
