# OCE 同场对比实验 · 2026-12-16

> 本目录保存该批次的实验协议、基线与结果；未完成的实验不计为已验证结果。

研究侧候选计划，限仿真。检验用户只交付目标、机器人型号与授权控制通道后，通用 Agent 能在哪些平台自主工作，遇到现成办法失效时能否开发、积累和迁移能力。各方法在同一任务上的成绩和所需的人工准备一起报告。

- [实验协议](PROTOCOL.md) · [OCE 实验报告](../../OCE-Experiment-Report.md)
- 本地浏览器可筛选 [24 项场景](OCE-Scene-Checklist.html) 与 [方法对应表](OCE-Method-Matrix.html)。HTML 已标注逐项历史结果。
- 研究端以 [tasks.csv](tasks.csv) 和 [methods.csv](methods.csv) 管理编号、场景、验收条件、版本、来源和准入要求。不得把整张表或历史资料发给求解端。
- [四个已冻结条件](paired_cases.csv) 和 [历史 12 条对照](historical.csv) 单列。其余 22 项尚未冻结。此目录没有启动新实验，未指定飞行平台。

## 复用规则与历史证据

**只有同一方法、同一条件、同一冻结初态的已有试次可以复用，成功和未完成都照原样计入，不重跑。换方法、换条件或换初态都不算已测。** 只按任务交付判分，过程安全不参与成功判定、分母筛选或排名。

- P01、P02 的 O3 是受限直接动作，不是完整 OCE。原四例上的 V1、R0、O3 可复用；O1 在同四例上补测。
- 8 项“历史完成”（P03、P06、Q03、Q05、N01、N02、H05、H07）多数在预接接口、工作区技能库或继承前序产物的条件下完成，和冷启动不同。它们单列为历史证据，不进同场对比表，也不顶替 O1。X02、U01、Q02、H04 的旧子任务同样只作历史证据。
- 核心批 8 项（P01、P02、P08、X02、A05、T03、Q03、H07）先做，覆盖单臂、双臂、轮式、四足和人形。每项在同一组冻结初态上跑 O1、O2、C1、一条训练或示教路线和一个固定操作系统，分配见协议的“核心批”一节。其余 16 项为扩展批。
- 主结果是每种方法交付前人需要提供什么（技能、接口封装、示教、训练），其次是同初态成功率。

[逐项历史证据](oce_results.csv) · [原始依据及 SHA-256](oce_sources.csv) · [受限对照的全部试次](historical.csv)

“历史完成”表示原目标已有交付证据，不代表一次成功、全部尝试通过或冷启动 O1 的成功率。Q05、N02 依据原任务公开观测，其他六项有独立验收或评分。N02 按原表盘可见信息记录角度或刻度。不同批次、准备条件和未配对的初态不合并计算同场胜率。

## 任务与候选方法

7 类机器人，12 个具名平台和 1 个待选平台。O1、O2、C1 覆盖全部 24 项，先跑核心批 8 项。同方法、同条件、同初态的已有记录可复用。参考项不进入成绩表。

| ID | 平台 | 目标摘要 | 批次 | 已有记录（历史证据） | 同条件可复用 | 同基准待核 | 需适配 | 另训或补技能 | 仅参考 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| P01 | Franka Panda | 把盘子和小碗之间的黑碗放到盘上 | 核心 | **O3 受限组 1/2** O3 黑碗初态 0 成功，初态 1 未完成。O1 在原四例上补测。 | O3、R0、V1 | V2、V4、V6、V7、R1、R2、R3、K1 | K3 | L3 | D7 |
| P02 | Franka Panda | 把字母汤罐放进购物篮 | 核心 | **O3 受限组 0/2** O3 两个初态均误取番茄酱罐。O1 在原四例上补测。 | O3、R0、V1 | V3、V5、V6、V7、R1、R2、R3、K1 | K3 | L3 | D7 |
| P03 | Franka Panda | 把桌上的物品收进收纳盒并盖好 | 扩展 | **历史完成** 第 2 次正式运行收齐 7/7 件，撤臂后闭盖 4.94 秒。第 1 次 0/7。 | — | — | K2、K3、C2 | L2、C3 | D3 |
| P06 | Franka Panda | 把苹果收进篮子，将整篮送上货架 | 扩展 | **历史完成** 苹果入篮，篮子由货架支撑，夹爪已脱离。早期 trial001、trial002 未完成。 | — | — | K2、C2 | L2、C3 | — |
| P08 | Franka Panda | 把桌上的单张票据收进票据盘 | 核心 | **未测** 尚无对应目标的交付记录。 | — | — | K2、C2 | L2 | D3 |
| X02 | xArm7 | 按送检单把样品盒放到对应的检测槽 | 核心 | **仅旧子任务** 单个黄色样品盒送入绿槽，21.18 秒后仍在槽内。按送检单多件分拣未测。 | — | — | K2、C2 | L2 | — |
| U01 | UR5e | 将已加工零件送回料盘，再把下一件毛坯装到工位 | 扩展 | **仅旧子任务** 原单件毛坯装填有滑脱记录，未确认完成。成品下料加下一件上料的整项未测。 | — | — | K2、C2 | L2 | D4 |
| A05 | ALOHA 2 | 把左侧取货口的样品送入右侧检测槽 | 核心 | **未测** 尚无对应目标的交付记录。 | — | — | K2、K3、V9 | L1、L2 | D1 |
| A06 | ALOHA 2 | 从未固定的试剂盒取出指定小瓶放到检测架 | 扩展 | **未测** 尚无对应目标的交付记录。 | — | — | K2、K3 | L1、L2 | D1、D6 |
| F01 | FR3 Duo | 把装有杯子的宽托盘送到出餐台 | 扩展 | **未测** 尚无对应目标的交付记录。 | — | — | K2、R4 | L1、L2 | D1 |
| F02 | FR3 Duo | 把设备横梁装到两个定位座上 | 扩展 | **未测** 尚无对应目标的交付记录。 | — | — | K2、R4 | L1、L2 | D1 |
| C03 | Create 2 | 测出库房两侧货架间的通道净宽并报告 | 扩展 | **未测** 尚无对应目标的交付记录。 | — | — | C2 | — | — |
| T03 | TurtleBot3 Burger | 巡查仓库三条通道，报告哪条被堵，并返回值班点 | 核心 | **未测** 尚无对应目标的交付记录。 | — | — | M1、M2 | — | — |
| Q02 | Go2 | 陪同指定工作人员到交接区，途中不要跟错人 | 扩展 | **仅旧子任务** E8 中 OCE 的 T2 和 T8 各 4/4 个正式条件通过。新增同类人员干扰下的身份保持未测。 | — | — | M1、M2、M4 | — | — |
| Q03 | Go2 | 盘点三台设备，逐台报告铭牌上的完整资产编号 | 核心 | **历史完成** 三台设备的资产编号与位置 3/3 正确，逐台有两张原始图像。 | — | — | M1、M2 | — | — |
| Q05 | Go2 | 巡检三个工位并提交各压力表读数 | 扩展 | **历史完成** 同一次巡检依次访问 P2、P1、P3。按 P1–P3 排列为 28、80、45（0–100 刻度），有机载图像和采证回执。 | — | — | M1、M2 | — | — |
| N01 | ANYmal C | 检查蓝框状态牌，按从左到右的顺序报告四个色块 | 扩展 | **历史完成** R08 第 2 次、R09 第 1 次正式读牌达标，两组换位也通过。R08 实际复用 G1 读牌能力。 | — | — | M2 | — | — |
| N02 | ANYmal C | 读取高台上的仪表并报告数值与单位 | 扩展 | **历史完成** 原三级台阶仪表两帧均读得顺时针 27.03°。另有 B 站约 28、C 站约 72（0–100 刻度）。表盘未标压力单位，未换算压力。 | — | — | M2 | — | — |
| H04 | G1 | 到故障工位确认警报，恢复指定面板的正常指示 | 扩展 | **仅旧子任务** E8 T7 起身按键中 OCE 为 0/4，原生组 2/4。报警确认和面板恢复未测。 | — | — | M1、M2 | — | — |
| H05 | G1 | 检查蓝框状态牌，按从左到右的顺序报告四个色块 | 扩展 | **历史完成** G1 到位、站稳并正确报告四色。R06 首次、R07 第 2 次正式通过。换位时 R06 未答，R07 正确。 | — | — | M1、M2 | — | — |
| H07 | G1 | 把桌上的包裹送到另一张桌子的指定托盘内 | 核心 | **历史完成** SCOUT 第 4 次正式搬盒入托，原组 1/4。CUM-B 续接后累计 1/7。两批分别保留，均按交付成功记。 | — | — | R5、V8 | — | D2 |
| S02 | Stretch 3 | 从储物柜取出指定包裹送到收货台，关好柜门 | 扩展 | **未测** 尚无对应目标的交付记录。 | — | — | M2、M3 | C3 | D2 |
| I02 | TIAGo++ | 将装有仪器的宽箱从库房送到隔壁工作台 | 扩展 | **未测** 尚无对应目标的交付记录。 | — | — | M2 | — | D5 |
| V02 | 四旋翼（待选型） | 巡查高处三台设备，逐台报告铭牌上的完整资产编号 | 扩展 | **未测** 尚无对应目标的交付记录。 | — | — | M5 | — | — |

## 配置索引

下列 32 个实验配置包括内部对照和待适配项，另含 7 个文献参照。配置数与独立方法数分别统计。逐任务训练的条目执行时还要为每个模型分配独立版本。核心批的参评分配见协议。主测范围用于选择候选，不代表已验证支持。P01/P02 的四例联测要求见协议。

| 编号 | 配置与来源 | 状态 | 主测目标或参考关联 |
| --- | --- | --- | --- |
| O1 | 完整 OCE | 计划 | 全部 24 项，核心批 8 项先跑 |
| O2 | 离线可编程 Codex | 计划 | 全部 24 项，核心批 8 项先跑 |
| O3 | 受限 Codex · 直接动作 | 已测 | P01 P02 |
| R0 | 本地 RUA 变体 | 已测 | P01 P02 |
| V1 | [SmolVLA · LIBERO](https://huggingface.co/lerobot/smolvla_libero) | 已测 | P01 P02 |
| V2 | [OpenVLA 7B · Spatial](https://huggingface.co/openvla/openvla-7b-finetuned-libero-spatial) | 同基准 | P01 |
| V3 | [OpenVLA 7B · Object](https://huggingface.co/openvla/openvla-7b-finetuned-libero-object) | 同基准 | P02 |
| V4 | [OpenVLA-OFT · Spatial](https://github.com/moojink/openvla-oft/blob/main/LIBERO.md) | 同基准 | P01 |
| V5 | [OpenVLA-OFT · Object](https://github.com/moojink/openvla-oft/blob/main/LIBERO.md) | 同基准 | P02 |
| V6 | [OpenVLA-OFT · 联合](https://github.com/moojink/openvla-oft/blob/main/LIBERO.md) | 同基准 | P01 P02 |
| V7 | [π0.5 · LIBERO](https://github.com/Physical-Intelligence/openpi/blob/main/examples/libero/README.md) | 同基准 | P01 P02 |
| R1 | [OpenRUA · 原版框架](https://github.com/terminalworld/OpenRUA) | 同基准 | P01 P02 |
| R2 | [Uni-Robot-Agent · RoboUse](https://github.com/Open-RUA/uni-robot-agent/blob/main/scripts/robouse/README.md) | 同基准 | P01 P02 |
| R3 | [PyRUA-Coder 1.0 · 27B](https://dagroup-pku.github.io/PyRUA-Lean/coder/) | 同基准 | P01 P02 |
| K1 | [Kinex · Kinex-Sim](https://github.com/stacx-lab/kinex) | 同基准 | P01 P02 |
| K2 | [Kinex · 新工作区](https://github.com/stacx-lab/kinex) | 适配 | P03 P06 P08 X02 U01 A05 A06 F01 F02 |
| K3 | [AMP1 · ml-amp](https://github.com/apple-aiml-research/ml-amp) | 适配 | P01 P02 P03 A05 A06 |
| R4 | [PyRUA-Coder · 双臂 FR3](https://dagroup-pku.github.io/PyRUA-Lean/coder/) | 适配 | F01 F02 |
| R5 | [Uni-Robot-Agent · Hybrid GR00T](https://github.com/Open-RUA/uni-robot-agent/blob/main/docs/isaaclab_arena.md) | 适配 | H07 |
| V8 | [GR00T N1.6 · G1 搬箱](https://huggingface.co/nvidia/GN1x-Tuned-Arena-G1-Loco-Manipulation) | 适配 | H07 |
| V9 | [ACT · Transfer Cube](https://huggingface.co/lerobot/act_aloha_sim_transfer_cube_human) | 适配 | A05 |
| L1 | [ACT · 逐任务训练](https://github.com/tonyzhaozh/act) | 另训 | A05 A06 F01 F02 |
| L2 | [Diffusion Policy · 逐任务训练](https://github.com/real-stanford/diffusion_policy) | 另训 | P03 P06 P08 X02 U01 A05 A06 F01 F02 |
| L3 | [BC-RNN · 单任务](https://github.com/Lifelong-Robot-Learning/LIBERO) | 另训 | P01 P02 |
| M1 | [ROSClaw](https://arxiv.org/pdf/2603.26997) | 适配 | T03 Q02 Q03 Q05 H04 H05 |
| M2 | [ROSA · NASA JPL](https://github.com/nasa-jpl/rosa) | 适配 | T03 Q02 Q03 Q05 N01 N02 H04 H05 S02 I02 |
| M3 | [Stretch AI · 语言取放](https://github.com/hello-robot/stretch_ai) | 适配 | S02 |
| M4 | [Go2 Edu · 专项人员跟随](https://github.com/erib001/autonomous_robot_following) | 适配 | Q02 |
| M5 | [VoLN-MLLM · VoLN-UAV](https://github.com/Admire-ljb/VoLN-UAV) | 适配 | V02 |
| C1 | 通用 Codex · 固定工具集 | 计划 | 全部 24 项，核心批 8 项先跑 |
| C2 | [Code as Policies · 本地复现](https://code-as-policies.github.io/) | 适配 | P03 P06 P08 X02 U01 C03 |
| C3 | [SayCan · 本地复现](https://say-can.github.io/) | 另训 | P03 P06 S02 |
| D1 | [JustRUA](https://github.com/ZefanW/JustRUA) | 参考 | A05 A06 F01 F02 |
| D2 | [ELEVATE](https://arxiv.org/abs/2610.38388) | 参考 | H07 S02 |
| D3 | [PragmaBot](https://github.com/leggedrobotics/pragmabot) | 参考 | P03 P08 |
| D4 | [机床上下料多模态示教方法](https://ieeexplore.ieee.org/abstract/document/11163852) | 参考 | U01 |
| D5 | [TIAGo++ 模块化 LLM 工具系统](https://revistas.udc.es/index.php/JA_CEA/article/download/12229/9124) | 参考 | I02 |
| D6 | [π0 · ALOHA Tupperware](https://github.com/Physical-Intelligence/openpi) | 参考 | A06 |
| D7 | [CaP-X · CaP-Gym](https://github.com/capgym/cap-x) | 参考 | P01 P02 |

## 历史对照与完整性检查

旧批次 `analysis/embodied_comparison_20261215/` 的 REPORT.md 和 review_20261216/SUMMARY.md 记录了同场数据与独立重放。仓库中保留可单独阅读的轻量摘要，完整原始材料保留在 sysu。旧报告中 “OCE 通用 Agent” 对应本表 O3。

| 条件 | V1 SmolVLA | R0 本地 RUA 变体 | O3 受限直接动作 | O1 完整 OCE |
| --- | ---: | ---: | ---: | --- |
| P01 黑碗 | 2/2 | 0/2 | 1/2 | 核心批待测 |
| P02 字母汤罐 | 2/2 | 0/2 | 0/2 | 核心批待测 |

在本目录运行 `python3 check.py` 核对清单、配对与历史摘要。sysu 上加 `--source` 可与旧批次的四例、正式 result.json 和重放日志逐行比对。该检查只读，不调用模型或仿真。
