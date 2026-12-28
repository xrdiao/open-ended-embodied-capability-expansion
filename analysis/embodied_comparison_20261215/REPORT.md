# OCE 具身方法同场闭环对比

四个冻结条件中有 4 个三组均可配对。SmolVLA 4/4，本地 RUA 变体 0/4，OCE 通用 Agent 1/4。每组计划 4 例。

## 逐例判分

| Franka Panda LIBERO 条件 | 物理步上限 | SmolVLA | 本地 RUA 变体 | OCE 通用 Agent | 配对验收 |
| --- | ---: | --- | --- | --- | --- |
| Spatial 0 · 初态 0 | 220 | [成功](results/vla/libero_spatial-0-0/result.json) · 80 步 / 8 次 / 133.0 秒 / 谓词判真 | [未成功](results/rua/libero_spatial-0-0/result.json) · 220 步 / 14 次 / 136.2 秒 / 物理步用尽 | [成功](results/peer-corrected/libero_spatial-0-0/result.json) · 103 步 / 9 次 / 573.1 秒 / 谓词判真 | 三组一致 |
| Spatial 0 · 初态 1 | 220 | [成功](results/vla/libero_spatial-0-1/result.json) · 88 步 / 9 次 / 39.4 秒 / 谓词判真 | [未成功](results/rua/libero_spatial-0-1/result.json) · 96 步 / 9 次 / 56.3 秒 / 求解器结束 | [未成功](results/peer-corrected/libero_spatial-0-1/result.json) · 162 步 / 14 次 / 767.9 秒 / 决策次数用尽 | 三组一致 |
| Object 0 · 初态 0 | 280 | [成功](results/vla/libero_object-0-0/result.json) · 142 步 / 15 次 / 73.9 秒 / 谓词判真 | [未成功](results/rua/libero_object-0-0/result.json) · 24 步 / 3 次 / 27.4 秒 / 求解器结束 | [未成功](results/peer-corrected/libero_object-0-0/result.json) · 114 步 / 10 次 / 499.8 秒 / 求解器结束 | 三组一致 |
| Object 0 · 初态 1 | 280 | [成功](results/vla/libero_object-0-1/result.json) · 129 步 / 13 次 / 53.5 秒 / 谓词判真 | [未成功](results/rua/libero_object-0-1/result.json) · 96 步 / 9 次 / 65.6 秒 / 求解器结束 | [未成功](results/peer-corrected/libero_object-0-1/result.json) · 123 步 / 13 次 / 684.1 秒 / 求解器结束 | 三组一致 |

## 物理、观测与初态

三组在 sysu 使用同一 Franka Panda 与 OSC_POSE，控制周期 20 Hz，MuJoCo 步长 0.002 秒。一次 env.step 计一个物理控制步。每例重置冻结向量并执行 10 步预热，再提供相同任务文字、同一双相机 RGB 和八维公开机器人状态。每个正式控制步都检验原始 LIBERO 谓词，首次为真即结束。

| 条件 | 固定初态 SHA-256 前缀 | 预热后 SHA-256 前缀 |
| --- | --- | --- |
| Spatial 0 · 初态 0 | 4e3eaf7a315b | 795c45643292 |
| Spatial 0 · 初态 1 | 6c2936dc25a9 | 3fa9c227c977 |
| Object 0 · 初态 0 | 6cd497651994 | b5834ee9c537 |
| Object 0 · 初态 1 | 2fe669827623 | 31a985984c87 |

配对按任务语义、仿真种子、原始初态向量、重置态、十步后全精度状态、八维公开状态、两路解码 RGB 和物理配置核对。最早一轮不计分预检的预热摘要曾与正式运行不同。该预检保留原件，两次冷启动复验保留了全精度向量且逐元素一致。每例目录包含初始双 PNG、逐步动作、谓词和时间记录。 [三组配对账本](logs/formal-three-way-pairing.jsonl) · [冷启动复验](logs/independent-frozen-replays.jsonl)

## 推理时间、预算与适配

| 方法 | 正式评估壁钟合计 | 模型请求合计 | 平台与手工适配 |
| --- | ---: | ---: | --- |
| SmolVLA | 299.8 秒 | 168.4 秒 | sysu CPU FP32，官方 LIBERO 微调检查点和 SmolVLM2。官方一次预测 50 个动作，执行前 10 步后重规划。 |
| 本地 RUA 变体 | 285.6 秒 | 242.5 秒 | sysu TITAN X Pascal / Vulkan。Qwen3-VL 4B 与 OpenRUA LIBERO 加载器、JustRUA 式绝对目标和误差反馈。每例 14 次，每次最多 256 生成 tokens，单目标前缀最多 20 步。 |
| OCE 通用 Agent | 2524.9 秒 | 465.0 秒 | lihe 原生 Codex gpt-6.2-sol，high / standard。每例 14 次观察—动作请求，每请求至多 20 个归一化动作。公开输入经 paired RD 转发。 |

两个本地模型按 900 秒评估壁钟运行，SmolVLA 的模型加载另为 156.4 秒。通用 Agent 把 900 秒累计上限用于原生模型请求，sysu 回路保护时限为 1800 秒。端到端壁钟包括初始化、评估、控制与文件中继。独立线程无预设任务技能或历史解法，输出结构化动作。运行环境隐藏研究目录与原有会话，评估器保留私有状态和判分。固定仿真种子在各方法中复用，当前原生接口未提供采样种子。 [原生模型计量](logs/native-inference.jsonl) · [基线模型与训练依赖](METHODS.md)

空间初态 0 首次按 900 秒端到端保护运行时推进了 93 步。评估端等待约 894 秒，截止时可回传的 11 次模型推理合计约 108 秒，另有一条结果在截止后返回。预算拆分后从同一冻结初态启动了全新的会话。原始运行和补跑均保留，正式表使用后者。对象任务的中继将同一轮公开 JSON 与原始 PNG 无损打包，合成联调校验了字节一致性。 [端到端保护下的首例](results/peer/libero_spatial-0-0/result.json)

SmolVLA 使用该基准的公开训练检查点。RUA 变体四例实际执行的 436 个控制向量均保持夹爪打开。本批结果覆盖两项任务和四个冻结初态。换机器人及其相机、动作契约、检查点和执行器适配没有额外正式试次。独立 smoke、准备失败和仅下载记录不计分。 [基线详细报告](REPORT_BASELINES.md) · [资产与权重来源](PROVENANCE.md)

空间初态 1 的原始运行在 95 步后由端到端保护结束，其中一条中继保存请求曾需恢复。使用独立新会话补跑后，它实际推进 162 步，耗尽 14 次决策时谓词仍为假。两份原始空间试次保留在 `results/peer`。四份正式盲测记录均在 `results/peer-corrected`。 [空间初态 1 原始记录](results/peer/libero_spatial-0-1/result.json)

通用 Agent 的四例原生推理分别为 `libero_spatial-0-0` 101.9 秒、`libero_spatial-0-1` 145.3 秒、`libero_object-0-0` 101.0 秒、`libero_object-0-1` 116.8 秒。空间补跑和对象试次使用独立模拟器与 Codex 会话，部分运行时间重叠，统计使用各例各自壁钟。

独立脚本对正式 VLA 与另外两组分别核验了 8 对双路初始 PNG 的解码像素。所有通道的最大像素差均为 0。 [独立逐像素审计](logs/formal-three-way-pixels.jsonl)

## 复跑与证据

- sysu 的 `run.sh` 和 `evaluate.py` 是三组共用的评估入口。按 `REPORT_BASELINES.md` 的命令复跑两条本地基线。
- lihe 项目内 `blind-control/README.md`、`solve.py`、`relay.js` 与 `unpack.py` 提供隔离原生会话和中继复跑方法。sysu `bundle_frames.py` 负责逐轮打包。各例的正式目录按上表链接选取。
- sysu `SHA256SUMS-evidence.txt` 核验基线证据，`SHA256SUMS-native.txt` 核验本批盲测与配对证据。

