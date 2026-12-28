# P01/P02 Panda 独立审计

V1 在十个共同初态上为 **6/10**，R0 为 **0/10**。新增六例分别为 **2/6** 和 **0/6**，两组共有十二条有效正式轨迹。O3 旧四例为 **1/4**，仅作受限直接动作历史对照。R1 原版十席均为结构性缺测，有效分母为 **0**。

## 逐例结果

每格给出首次判真步或未交付的终止原因及控制步数。旧正式结果逐格保留原值。

| 场景 / 初态 | 来源 | V1 | R0 | O3（历史对照） |
| --- | --- | --- | --- | --- |
| P01 spatial-0-0 | 旧 | 成功 80 | 用尽控制步 220 | 成功 103 |
| P01 spatial-0-1 | 旧 | 成功 88 | 主动结束 96 | 用尽决策 162 |
| P02 object-0-0 | 旧 | 成功 142 | 主动结束 24 | 主动结束 114 |
| P02 object-0-1 | 旧 | 成功 129 | 主动结束 96 | 主动结束 123 |
| P01 spatial-0-2 | 新增 | 用尽控制步 220 | 主动结束 24 | — |
| P01 spatial-0-3 | 新增 | 成功 86 | 主动结束 24 | — |
| P01 spatial-0-4 | 新增 | 用尽控制步 220 | 主动结束 60 | — |
| P02 object-0-2 | 新增 | 用尽控制步 280 | 主动结束 100 | — |
| P02 object-0-3 | 新增 | 成功 131 | 主动结束 96 | — |
| P02 object-0-4 | 新增 | 用尽控制步 280 | 主动结束 24 | — |

## 冻结与原始证据

- 核对 `panda_cases.csv`、两版 `paired_cases.csv`、`panda-pairing.json` 和 `panda-freeze/`。前四行顺序和字段完全一致，新增行按 P01 索引 2–4、P02 索引 2–4 排列，种子按原式计算。清单三项入口、70 份冻结文件及新增入口和运行协议摘要全部通过。
- 从实际使用的 LIBERO `.init` 直接读取十个向量。逐例与冻结 NPZ 的 fixed 向量逐元素相等，fixed 和 warm 向量的字节 SHA-256 与三处登记相符。十个预热后摘要互异。两路预先指定相机的全部冻结首帧及各正式轨迹的首帧和首轮决策图像均解码为 256×256 RGB，文件摘要和原始像素摘要一致。原场景源码确认为 Franka Panda、OSC_POSE、20 Hz、MuJoCo 基本步长 0.002 秒，`[0,0,0,0,0,0,-1]` 预热十步，八维状态。P01 的 220 步限额按 `On(akita_black_bowl_1, plate_1)` 判分，P02 的 280 步限额按 `In(alphabet_soup_1, basket_1_contain_region)` 判分。初始谓词均为假，成功时在首次为真处结束。[逐例摘要](evidence.json)
- 逐字段从旧正式 `result.json` 校验 `historical.csv` 和 `panda-pairing.json` 的十二行。原始 `result.json`、`trace.jsonl` 均与旧证据清单一致，旧复核的 1,377 个控制记录与本次读取的正式步号、八维状态和谓词逐步一致。旧 R0 四例保留 fixed 和 warm 原始摘要，旧独立回放复核这两个摘要，配对的 V1/O3 各自保存了原数组。主表复用标志仅对 V1/R0 置真。审阅时的 `seats.csv` 是含计划和初始状态的登记表，结果取自正式轨迹和配对表。[逐例摘要](evidence.json)
- V1 用旧评估器、同一 checkpoint 和官方处理器，记录 CPU FP32、每轮至多 10 个控制动作。R0 用 Qwen3-VL 4B、本地 Vulkan 服务、14 次决策、每次至多 256 tokens 和 20 步，二者使用原 900 秒评估壁钟。旧评估器、场景文件和两套策略的摘要均与原归档一致。基线的正式 stdout 逐条匹配各自终止 JSON，两个正式脚本退出码均为 0。初次 V1 CLI 只接受 0–3 的索引并在参数解析时退出，十二条新增正式结果来自六例入口。权重严格加载及四项摘要可复查本轮 `logs/panda-vla.log`、`logs/panda-rua-model.log`、`logs/panda-weights.log`。[静态复核脚本](verify_panda_evidence.py)

## 新增物理轨迹

在 sysu 用冻结场景独立重放新增十二条轨迹的 **1,545** 个已执行控制。逐步复现两路首帧像素、初始及预热态摘要、八维状态、原谓词序列和首个判真步。公开状态最大绝对误差为 0，控制累计仿真时间最大误差为 1.52×10⁻¹² 秒。两条成功均为 V1，即 P01 spatial-0-3 第 86 步和 P02 object-0-3 第 131 步。R0 六例均结束了有控制记录的正式测试，原谓词始终为假。[重放逐例结果](replay.jsonl) · [重放脚本](replay_completed.py)

## R1 同场边界

sysu 上的上游 checkout 为 `429a0ea029973a9ee91b92a76b669a70ee3ff42d`，工作树干净。原版 LIBERO 通过 ROS 2 Twist、FollowJointTrajectory、GripperCommand 使用 JOINT_POSITION 内环，原配置发布 640×480 相机并依赖 Jazzy、Cap-X 和 MoveIt。上游控制器源码记载 OSC 试验的关节轨迹残差约 0.23 rad。公共 Panda loader 支持指定控制器，相机也可配置。将原 ROS 关节接口接到 OSC_POSE 并约束可见传感器、控制步和交付计量，需要独立适配与验收，适配版须另行登记。原版默认后端和预算还涉及 Claude、500 次决策与 240 分钟活动时间，原生可选 Codex 后端不解决物理契约差异。sysu 的 PATH 找不到 Docker、Podman、ROS 2 CLI，且 `/opt/ros` 不存在。原版与适配版均无本批正式轨迹。[独立源码核查](r1-source.txt)

## 原生会话与复核范围

独立原生 Codex 线程 `01a27c42-369c-7c51-abfb-4c9c95fa14ae` 运行在 lihe，原生 turn 证实 `gpt-6.2-sol / high` 和 `on-request / auto_review`。主控证实 lihe 原生全局为 Standard（`default`），派发没有优先档覆盖。Fusion 子线程在 RD 设置界面不可见，服务档证据来自这条主控回执。数据处理和复放均经 RD 在 `sysu-System-Product-Name` 完成。复放只执行归档中的控制向量，未调用策略进行求解。运行与输出仅占用审计目录，旧批和原席证据保持只读。[原生及宿主回执](native-receipt.json)
