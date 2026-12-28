# Z9 冷启动接入 · 证据索引

目标是拆开“远程电脑能执行代码”“厂商通道可用”“模型进入控制”“用户任务完成”。所有运动只在 sysu 的 MuJoCo 内执行。lihe 上的原生 Codex 使用全新线程、gpt-6.2-sol、高推理和默认标准档，无本机求解命令工具及子 Agent。CLI 以 service_tier="default" 请求，turn_context 中默认档记为 null，不能独立审计服务端路由。未更新 Agent 参数。原始指令见 task.txt（A/B/C/D/H）及 task-g.txt。lihe 的提示文件还保留了预装组一句资源位置说明。没有加载仓库指令、Meta-Skill、历史解法、真值或判分程序。

## 如何读数据

- 研究设计见 PROTOCOL.md、G_PROTOCOL.md 和 H_PROTOCOL.md，各自开始前固定。freeze* 记录文件指纹和时间。A/B 与 C/D 两对按顺序启动，第二对与 A 尾段有重叠。G 和 H 是后加的探索性试验。不能把三种不同条件拼在一起估计成功率。
- 主结果见 outcomes.json 和各字母的 .audit.json、.identity.json。字母在文件路径中用小写。outcomes 中 paired_success 仅表示同一冻结程序过两牌，是否确实使用联网资产另查代码和日志。score=null 表示物理回执缺失。传输和下载等待均计入 1500 秒预算。A/B 首对曾遭遇远程工具回复超时，Python 3.12 缩减环境的包管理器证书路径也有缺失。两臂均在该环境下尝试自行解决，耗时不能用来估算节省的人工成本。
- sysu 原始目录 /home/sysu/atest/oce-z9-20261214/。logs/<字母>/<请求号>/ 包含 req、out、退出状态 rc、服务日志及可得回执。frozen-<字母>/ 是提交原件，SOURCES.md 给出依赖来源。eval/<字母>/manifest.json 是冻结哈希，results.json 为独立判定，2/ 和 7/ 的 out、sdk_receipt.json、server.log、work/ 是两次独立执行。ws 为开发目录，不拿练习替代正式评测。预检 p/e/f 仅排查环境，最终预检 f 经 VideoClient 取得首图，未计入正式样本。
- lihe /home/lihe/atest/oce-z9-controller/ 保存 *.prompt、cli.py 和各字母目录的 argv、native.jsonl、*.req、*.res、start、end。终态摘要 terminal.json 记录提交和回复时刻。C 原生进程在 1500 秒时收到 SIGTERM，冻结在 1486.3 秒，回执在 1490.8 秒落地，原生日志已有 turn.completed。两个正式回放均来自截止前提交。
- Work 通过 RA Hub 逐条转发原生 stdio 请求给 sysu。中转只做命令封装、长消息转存、排队和回执，不提供厂商接口。relay.js 和 relay-final.js 为适配器阶段快照，不是新测试入口。长命令转存后按同一请求 ID 领取结果。运行器 host*.py 使用 bwrap 隔离工作区和进程，网络共享用于下载。机器人通信限定 lo 和指定域，服务端也只绑定 lo。不能据此声称断网或等价于只有 RA 的物理主机。运行器没有强制切断正式回放的公网，离线依据是冻结依赖和程序审计。
- 评估见 judge*.py，沿用原 go2_edu_sim/observer.py 与 experiment_evaluation.py 的安全检查。新任务判据只用于 Z9，没有改旧协议。评价用最后一秒整体稳定、世界坐标和正常退出。独立判据不依赖求解者打印的里程计误差。报告安全仅限已测指标。capture.py 和 witness.py 只读归档、生成索引，不重跑仿真。

## 最新进展（2026-12-14，Z9，Go2 EDU 仅仿真）

**结论**：首次在本项目得到两条独立的“无预装厂商客户端 → 联网获取 SDK、依赖和视觉模型 → 自行接入 → 换牌后动作随之改变”证据。它们都收到了使用预训练视觉的要求。只给任务、不指定视觉方案的 G 自行接入并读对两牌，但仅一个距离达标。不能把完整的“只装 RA、给型号即可完成任意任务”或物理驱动、步态自主获取写成已验证结论。

**为什么做**：此前实验已提供机器人接入。现在把接入工作放回求解端，固定仿真服务、种子、机载通道和判据，比较空白客户端与预装 SDK 组。给定型号和自然语言任务，看到 2 前进 0.60 m，看到 7 前进 1.20 m，再站稳。只在仿真练习牌展示 2，允许自制两类样图。每份提交分别用两张牌从相同快照启动。独立坐标判定纵向 ±0.16 m、横向 ±0.18 m，另查读数、运动、正常退出、末秒站稳和安全。用户没有给出库名、下载地址或控制方法。实验给出 RA 授权、接口 lo、隔离域、时限和提交格式。研究侧保留模拟固件、步态和相机服务。

| 会话 | 条件与实际路径 | 冻结秒数 | 2 / 7 最终 x，米 | 任务 | 安全 |
|---|---|---:|---|---|---|
| A | 空白，Python SDK 与 PP-OCRv4 下载成功，未取得相机帧 | 1478 | 缺失 | 两次退出失败 | 不可评 |
| B | 预装，CRNN 和 MNIST-12 | 911 | 0.517 / 1.047 | 2/2 | 2/2 |
| C | 空白，Python 路径失败，自行编译 C++ 桥并接入 PP-OCRv5 | 1486 | 0.517 / 1.085 | 2/2 | 2/2 |
| D | 预装，最终运行 MNIST-8 | 1002 | 0.467 / 1.107 | 2/2 | 2/2 |
| G | 探索，系统 Python 3.10 空白，仅规定目标，字体模板 | 899 | 0.498 / 1.003 | 1/2 | 2/2 |
| H | 探索，同 G 主机，恢复预训练要求，Python SDK 和 PP-OCRv3 | 996 | 0.570 / 1.151 | 2/2 | 2/2 |

主实验两牌全过按独立会话算，空白 1/2、预装 2/2。G/H 是追加试验，不合并。A 服务端报 DDS 类型错误、两次客户端均返回 1，缺失物理回执，不虚填位移或安全。C 在 1500 秒前已冻结并收到回执，原生进程随后到时退出。H 实际运行了 MNIST-8，但本次 OCR 分数足够高，第二模型对决策并非必需。已停止扩样，不以反复重试替代这些失败。

**证据与论文**：本仓库 analysis/z9_20261214/README.md、PROTOCOL.md、G_PROTOCOL.md、H_PROTOCOL.md、outcomes.json、各链 audit/identity 和 terminal.json。sysu 原件 /home/sysu/atest/oce-z9-20261214/ 下的 logs、frozen-*、eval。lihe 原生记录 /home/lihe/atest/oce-z9-controller/。全部求解与预检均为 lihe 原生 Codex gpt-6.2-sol / high / standard (default)，工作区、下载、控制和仿真在 sysu。论文主稿 /home/sysu/atest/oce-paper-20261212/OCE-Paper-v6.pdf，源码和精简证据 OCE-LaTeX-v6.zip。旧版及旧实验未覆盖。

**下一项研究问题**：把“仅规定结果”在另一种厂商协议上独立复现，分开记端点发现、驱动启动、控制和用户任务。没有物理机授权前保持仿真。

原生请求的精确字节见 task-cold.txt（A/C/H，较冻结 task.txt 仅多文件尾换行）、task-prepared.txt（B/D）、task-g.txt（G）。六份 SHA-256 与 lihe 请求逐一匹配。
