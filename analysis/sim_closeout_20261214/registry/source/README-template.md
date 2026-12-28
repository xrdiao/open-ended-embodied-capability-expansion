# OCE 实验归档

本目录是 OCE、早期 Robot Agent 和 Franka 实验的统一入口。归档位于 **sysu** 的 `/home/sysu/atest/oce-experiment-registry`。材料来自既有报告、运行回执、评分、能力包、台账、原始路径和 Git 历史。

**P7 已验收**　[整体方法对照](P7-G1/OCE-P7-G1-R16-R19.md) · [复算证据](P7-G1/OCE-P7-G1-R16-R19.zip) · [29 条运行](P7-G1/P7-runs.csv)。两链均通过，OCE 全链用时多 14.2%。见问题 Q19。

**P5 已验收**　[从零起身对照报告](P5-G1/OCE-P5-G1-R12-R13.html) · [复算证据包](P5-G1/OCE-P5-G1-R12-R13.zip) · [R12 验收](P5-G1/r12-acceptance.md) · [R13 验收](P5-G1/r13-acceptance.md)。两组仰卧均通过。冻结后仅 R13 在俯卧和侧卧也通过。每组各一次独立求解，R12 由指令禁止联网获取，R13 自主选择联网。

本次登记 **__SERIES_COUNT__ 个系列、__SESSION_COUNT__ 次独立求解、__RUN_COUNT__ 条运行记录**，含中断。去重后共 __SOURCE_COUNT__ 条路径或历史取证来源。计数由 collect/build 重建。

**E3–E6 已补登**　[获取许可配对](registry.html#E3) · [条件变化先导](registry.html#E4) · [独立重复](registry.html#E5) · [更新与新获取](registry.html#E6) · [换环境恢复](registry.html#RESTORE)。E5/E6 正式、复用和恢复共 26 次，练习 31 次；两次 RESTORE 均通过任务。基础设施事件单列。安全字段由冻结阈值后的离线补评 sidecar 更新，原评分保留在条目详情。

## 查实验与派发前查重

1. 先用[离线总表与问题矩阵](registry.html)查任务和机器人，再按系列、层级、类型和任务结果筛选。打开同一行的实验 ID 可看初始条件、实际效果、来源路径和证据副本。搜索框支持多个关键词。
2. 核对[问题矩阵](registry.html#questions)，判断历史任务已做、具体对照已完成，或仅验证了部分条件。逐项比较目标、场景与初态、模型、技能库、缓存、联网权限、实际查网与加载、预算、验收版本。任一条件不同，先记录差别和此次问题，避免重复派发同一对照。
3. 用[总表 CSV](registry.csv)、[JSON](registry.json)或[问题矩阵 CSV](questions.csv)交叉核对。单项可用 `registry.html#实验ID` 直接打开，`entries/实验ID.json` 提供完整字段。大文件以[来源清单](sources.csv)中的绝对路径定位。

| 要查什么 | 实验入口 |
| --- | --- |
| E3/E5 获取许可的三个完整 W/N 配对，含缺失与排除链 | [E3](registry.html#E3) · [E5](registry.html#E5) |
| E4 机制先导与 E6 更新／新获取饱和结果 | [E4](registry.html#E4) · [E6](registry.html#E6) |
| 保存产物在新运行环境恢复，Go2 同功能更新新增能力为零 | [RESTORE-G1](registry.html#RESTORE-G1) · [RESTORE-Go2](registry.html#RESTORE-Go2) |
| 苹果入篮、篮筐上架、释放，含两次失败和自主获取成功 | [FRANKA-TRIAL](registry.html#FRANKA-TRIAL) · [FRANKA-SKILL001](registry.html#FRANKA-SKILL001) |
| Go2、ANYmal C 步态与导航、登阶和仪表巡检 | [GO2-EARLY](registry.html#GO2-EARLY) · [ANYMAL-EARLY](registry.html#ANYMAL-EARLY) |
| G1 初期接入、绿色目标导航、Task 001–008 有证据的移动操作阶段 | [BASE-G1](registry.html#BASE-G1) · [G1-EARLY](registry.html#G1-EARLY) |
| 二维码初次获取、五设备顺序、A/B/C/D 消融 | [QR](registry.html#QR) |
| Panda/ALOHA 分类收纳、叠书、闭盖、自然任务迁移 | [STORAGE](registry.html#STORAGE) |
| G1 搬盒 frontier、cumulative transfer | [FRONTIER](registry.html#FRONTIER) · [CUM](registry.html#CUM) |
| longitudinal-001 积累、重置、基线及中止，P0/P1 诊断与重评 | [LONG](registry.html#LONG) · [P01](registry.html#P01) |
| ALOHA 弯管几何和 VGN 预试、G1 三倒姿预试及 R01 | [P2-PIPE](registry.html#P2-PIPE) · [P2-GETUP](registry.html#P2-GETUP) |
| G1 起身后按键、改倒姿、巡检牌 | [R02](registry.html#R02) · [R03](registry.html#R03) · [R04](registry.html#R04) · [R05](registry.html#R05) · [R06](registry.html#R06) · [R07](registry.html#R07) |
| ANYmal C 蓝牌，rong 求解与 sysu 换位 | [R08](registry.html#R08) · [R09](registry.html#R09) |
| ALOHA 关盖，正式、独立验收与诊断换位 | [R10](registry.html#R10) · [R11](registry.html#R11) |
| 多种本体接入、能力包与框架验收 | [BASELINE](registry.html#BASELINE) · [SKILL](registry.html#SKILL) · [FRAMEWORK](registry.html#FRAMEWORK) |

## 读数口径

- **系列、会话、运行、记录**是四种索引层级。独立求解以新主会话为单位。早期 Work 直接执行、本体验收、复位续作、同线程续接、冻结控制器换位、练习和文档副本均依来源身份登记。运行 ID 一般为 `会话ID--原始运行ID`。只有报告能定位的旧运行使用报告内标签。同一运行的捕获副本、能力包引用和评分记录用来源关联。
- 原始冻结任务和过程安全字段分别保存。原始评分需要语义复核时，保留评分器状态并引用独立验收。公开采证、程序回执、Agent 自评、正式验收、事后重评和诊断分别注明来源。P1 对纵向的 31 个历史会话事后重评，原任务 23 通过变为语义 25 通过，原安全通过/失败/未充分评价为 6/7/18，重评为 4/6/21。用户中止的最后 1 个会话保留其活动和停机证据，排除终点比较。
- 联网授权、实际检索、工件获取、成功调用和闭环物理效果各有证据门槛。Scout 自述、缓存命中、运行源文件、指令及传感器分别标注。二维码 A/D 的最小配置仍有四个基础包和公开 Go2 SDK，C/D 的执行条件为协议禁止新增获取及 `PIP_NO_INDEX`。Go2 trial_002 确认冻结空技能库和联网获取，严格空缓存及匹配断网仍缺证据。
- R08/R09 的正式与练习来自 rong 的小型摘要，换位复验来自 sysu。R10 两次原正式均未通过任务，第二次自评成功且实际闭合，冻结归因和安全仍失败。R10 诊断换位任务过、安全失败，R11 第二次正式和冻结换位均通过任务及安全。换位与诊断各保留其物理运行和原评分。
- 墙钟用时保留原口径。`wall_basis` 说明从受理、实际启动、单轮停机或原生回合计时。`sim_seconds` 记录仿真时间。未知表示缺证据或不可直接同口径比较。

## E3–E6 的解释边界

- E3 第二对和 E5 两对中，W 的就绪时间均较 N 短；三个配对各自报告，不与历史先导合并估计效应。两组冻结控制器都只通过仰卧，不能称适用范围扩大。E3 W1 路由缺陷和 W3 主机中断保留未观察状态。
- E4 是机制先导；E6 的四条开发链首用与复用共 8/8 PASS，R/C 就绪时间没有一致方向。C1 和 E4-C 绕行保持可见；C2 首用和复用均记录九点几何代理遮挡。C2 FIRST 的 25.4/25.9 s 原始图像仍露出脚或小腿，REUSE 的 26.9/28.4 s 原始 RGB 中目标身体不可见。几何代理不等同于连续逐像素全身遮挡。任务成功率饱和，不区分更新与新获取，不能推断更新无效。
- 同功能实现更新不计新增能力。Go2 原共享条目以 19e22d48252c54d36a815be371d34be5a0856973 归位，新增能力数为 0。两次环境恢复验证保留、部署和再次使用，不属于新获取样本。
- N1、C1 和 RESTORE-Go2 基础设施中断单列，保留原受理、原线程和原提交；不当作机器人动作失败。离线安全缺失维度写为 INSUFFICIENT_TELEMETRY，不把缺测当 PASS。

## 来源范围与缺口

E3–E6 本轮来源运行均已映射。全量盘点仍发现 **__UNMAPPED_COUNT__ 条**本轮范围外历史运行尚未登记，完整列表保留在 coverage.json；本轮不将其补成新研究样本，也未弱化 build 的全量覆盖门槛。

- [覆盖核验](coverage.json)列出逐项目目录统计、运行匹配、关键计数和路径状态。盘点包含 sysu 的 `franka_agent_trial`（tasks、runs、workspaces、skills、HANDOFF 和可达 Git 历史）、`robot-baselines-expansion-20261208` 和相关 `oce-*` 项目树。保留[Git 历史](git-history.txt)和[初始交接](git-initial-handoff.md)。依赖、外部资产树和缓存目录按用途剪枝，预训练权重和大轨迹以可确认路径及已有指纹索引。
- [早期存档报告](source-reports/)与[原 Library 条目索引](source-reports/links.json)补齐历史阶段。早期 rong Franka 项目、lihe 原生线程和历史 Scout 工作区的路径来自存档，当前未直接打开。sysu 已盘点树中没有恢复到多份旧 `phase0_workspaces` 原目录。G1 Task 004 未找到可独立确认的正式运行材料，Task 005 的 7 次练习仅在报告合计与阶段描述中可确认，Task 007/008 以技能留档为主。参见[路径缺口 CSV](path-gaps.csv)与条目内原报告。
- 原报告的测量边界仍适用。早期公开取证通常缺独立全程安全评价，执行失败和未完成阶段保留。目录中的研究报告、代码指纹、归档包和早期公开证据可能引用原位图像、视频、权重和控制器。离线归档带关键文本和小型结构化证据，大文件在来源清单中就地引用。
- `sources.json` 和 `sources.csv` 包含原主机、原绝对路径、大小、可用 SHA-256、既存评分指纹和离线位置。相同字节的小型文件共享一个离线副本，来源仍各自可查。rong 摘要的 SHA-256 对应原文件字节，离线 JSON 按字段重排。大文件无既存指纹时保留路径及字节数。

## 离线检索和增量

[下载离线汇总 ZIP](oce-registry-offline.zip)。解压后用浏览器打开 `registry.html`，或在终端用标准库脚本查询。

```bash
python3 -B lookup.py --questions 空缓存
python3 -B lookup.py --level 会话 G1 搬盒
python3 -B lookup.py --id R10
python3 -B build.py --check
```

维护入口是 `additions.json`、`questions.tsv`、`collect_recent.py`、`README-template.md` 和各历史系列的映射。`README.md` 由 build 的 render 阶段生成，不直接编辑。E3–E6 协调台账的校验副本与原主机指纹见 `source-reports/E3-E6/manifest.json`。新条目先按独立主线程、原始运行 ID、原控制器 / 输入 / 输出指纹和条件查重。为同一会话的续接、原程序复验或诊断追加 `runs`，并以 `id` 指向已有会话。仅新实验条件且存在新主会话时才新增独立求解条目。新增来源可填 `evidence`，并把可能改变派发决策的新对照更新到问题矩阵。

```json
{
  "entries": [
    {
      "id": "本次确认的新会话ID",
      "group": "STORAGE",
      "title": "任务目标",
      "kind": "独立求解",
      "path": "/home/sysu/atest/oce-项目",
      "evidence": ["/home/sysu/atest/oce-项目/原验收.json"],
      "meta": {"native_thread_id": "主线程ID"}
    }
  ],
  "runs": [
    {"id": "本次确认的新会话ID", "path": "/home/sysu/atest/oce-项目/runs/任务/formal_原始运行ID", "kind": "正式"}
  ],
  "evidence": [
    {"id": "本次确认的新会话ID", "path": "/home/sysu/atest/oce-项目/能力复用记录.json", "role": "实际调用"}
  ]
}
```

追加时填好任务/安全、结果依据、证据路径与初始条件。sysu 在本目录运行 `python3 -B build.py` 再 `python3 -B build.py --check`，核对覆盖数与路径差异，然后用 `python3 -B pack_offline.py` 更新离线包。生成器只读取已存在的证据。

