# OCE lihe 单机执行批次 1221c

- 研究批次目录 /home/lihe/atest/oce-supp-run-1221c/。准备目录 oce-supp-stage-1221b 保留为调整前的只读来源。当前批次以 SEATS.json、DISPATCH.csv、runner/manifest.sha256 和 RELEASE.sha256 为准。
- 使用本机 OCE 自动派发 v2 的批次专用副本 ../oce-dispatch-v2-supp1221c/oce-dispatch。保留双通道、原生 Codex、guard、回执和关闭记录。原版仅支持 4 个固定编号、sysu 远端设备和 8 小时运行。副本改为 36 个本地席位、按阶段等待前序关闭、48 小时服务上限。不得借用暂停批次。
- 每个会话从启动计 3600 秒，包括联网、工具、练习和提交。最多 30 次实际练习，按唯一请求计，允许提前交付。Go2 各巡检任务 4 个场景，G1、Panda 各 3 个，声音 12 个。正式输入及指标隔离，挂载仅为公开样例、授权前序与依赖。每席只能提交一次。开发期允许联网的会话收到使用建议；对照详见任务原文。工具回执按预检设置留存。
- 汇总须等 runner/dispatch/BATCH_TERMINAL.json，核验 formal_returncode、SUMMARY.md、review.json 和 evidence.sha256。development.csv 记录开发成本，executions.csv 区分最多 480 次新程序执行、96 次重放。受上游交付影响，缺测或失败照实保留。预检、联调和测试程序不计样本。外部包获取及 prior 导入仅是行为线索，不能单独证明受益。
- 画面来自原始位姿重渲染，每个有相应结果的单元取首个成功及首个失败工况，保留所有有效轨迹。设备事件及冻结哈希用于独立重算，不代替对每个物理接触的二次测量。
