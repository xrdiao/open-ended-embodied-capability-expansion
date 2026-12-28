# OCE E3–E6 注册表收尾

E3–E6 本轮补登完成，覆盖全部 106 条真实物理档案，包括排除练习与基础设施预检，并单列未观察到的正式槽位和基础设施事件。新增 144 条层级索引含五个系列。没有启动新求解或物理运行。

## 当前计数

- 全注册表：27 个系列、85 次独立求解、693 条物理运行记录，合计 922 条层级索引。
- E5/E6：正式、独立复用、运行环境恢复共 26 次；公开练习 31 次。RESTORE-G1 与 RESTORE-Go2 的任务结果均 PASS。
- E3–E6 新登记 106 条真实运行均附离线安全审计：FAIL 68，INSUFFICIENT_TELEMETRY 38；原任务与原 safety 字段保留在详情。缺少遥测不记 PASS。
- 获取许可按 E3 与 E5 分批保留；三个完整配对只作条件化观察。E4 机制先导单列。E6 饱和结果不能解释为更新无效。

## 实际命令和边界

| 命令 | 退出码 | 说明 |
|---|---:|---|
| python3 -B build.py | 1 | E3–E6 来源映射完整、结构/扫描/JSON 错误为零；全局仍有 47 条范围外历史运行未映射，触发现有覆盖门槛。|
| python3 -B build.py --check | 0 | 当前导出 JSON/CSV、父子身份、原物理ID和离线哈希一致。|
| python3 -B pack_offline.py | 0 | 既有检查通过后重建离线包。|

47 条历史缺口位于 oce-paper-20261212（24 条）和 oce-research-20261212（23 条），均不属于本轮 E3–E6；本轮保留缺口清单，不改门槛、不补录范围外样本。README 由 README-template.md 经现有 render/build 生成，未直接改生成物。

初次全量 build 被 RA 单命令 60 秒上限终止，操作回执明确为 SIGKILL/timeout；随后改为本机后台运行既有脚本。最终 build 实际完成约 89 秒，生成物和实际退出码均保留。该维护过程不消耗机器人额度。

## 文件与来源

注册表：/home/sysu/atest/oce-experiment-registry。完整离线包 oce-registry-offline.zip（32,076,249 字节，4,480 文件）。输出 SHA-256 见 final-verification.json。

协调台账通过授权 Hub 从 lihe 复制到 source-reports/E3-E6/{E3,E4,E56}，原路径与传输后指纹保留在 manifest.json。原始物理证据仍在 sysu 原实验目录。

注册表目录不是 Git 仓库。本轮七个源文件、diff、协调源指纹、paper-data.json 和生成回执已放入 franka_agent_trial/analysis/sim_closeout_20261214/registry，供研究主会话统一纳入本轮提交；未新建仓库，未触及他人改动。

## C2 描述更正

C1 与 E4-C 保持可见，不能外推整个 C 组。C2 首用和复用均记录九点几何代理遮挡；FIRST 的 25.4/25.9 s 原始图像仍露脚，REUSE 的 26.9/28.4 s 原始 RGB 中目标身体不可见。几何代理不等同于已逐像素证实的连续全身遮挡。已修正 README 源模板和 Q21，随后通过现有 build/check/pack 重建；分数、物理计数与原始记录均未改。
