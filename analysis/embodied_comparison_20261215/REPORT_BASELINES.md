# Franka Panda LIBERO 配对基线闭环

同一 sysu 仿真。Spatial 任务 0 和 Object 任务 0 各用固定初态 0、1，分别限 220 和 280 个物理控制步。每次控制为一次 env.step，控制周期 20 Hz，MuJoCo 步长 0.002 秒。预热 10 步不计入物理预算，独立 smoke 不计分。每步调用原始 LIBERO 谓词。

| 冻结条件 | SmolVLA | 本地 RUA 变体 | 初态与观察 |
| --- | --- | --- | --- |
| libero_spatial-0-0 | [成功](results/vla/libero_spatial-0-0/result.json)，官方谓词判真，80 步 / 8 决策 / 133.0s | [失败](results/rua/libero_spatial-0-0/result.json)，物理预算耗尽，220 步 / 14 决策 / 136.2s | 逐项相同 |
| libero_spatial-0-1 | [成功](results/vla/libero_spatial-0-1/result.json)，官方谓词判真，88 步 / 9 决策 / 39.4s | [失败](results/rua/libero_spatial-0-1/result.json)，模型结束，96 步 / 9 决策 / 56.3s | 逐项相同 |
| libero_object-0-0 | [成功](results/vla/libero_object-0-0/result.json)，官方谓词判真，142 步 / 15 决策 / 73.9s | [失败](results/rua/libero_object-0-0/result.json)，模型结束，24 步 / 3 决策 / 27.4s | 逐项相同 |
| libero_object-0-1 | [成功](results/vla/libero_object-0-1/result.json)，官方谓词判真，129 步 / 13 决策 / 53.5s | [失败](results/rua/libero_object-0-1/result.json)，模型结束，96 步 / 9 决策 / 65.6s | 逐项相同 |

## 分母与运行时间

- SmolVLA，计划 4 例，计入 4，成功 4/4（100%）。439 个物理控制步，45 次决策，合计 299.8 壁钟秒，其中 168.4 秒用于模型决策。
  正式进程另用 156.4 秒加载模型和处理器。
- 本地 RUA 变体，计划 4 例，计入 4，成功 0/4（0%）。436 个物理控制步，35 次决策，合计 285.6 壁钟秒，其中 242.5 秒用于模型决策。

SmolVLA 以 CPU FP32 推理，保留官方 50 动作预测和每 10 步重新规划。本地 Qwen3-VL RUA 变体经 Titan X Pascal 上的 Vulkan 推理，每次最多生成 256 tokens，最多 14 轮绝对目标决策，每轮最多 20 步。两个方法的推理平台和决策频率各自记录。样本仅覆盖两个任务和每任务两个冻结初态。

本地 RUA 实际执行的 436 个控制向量中，夹爪均保持打开指令。轨迹包含调整绝对位姿和继续接近目标的模型决策。三例在谓词为假时由模型结束，Spatial 初态 0 跑完 220 步。这是此次适配中已观察到的失败方式。

## 审计

- 四对正式初态和双图的逐项核验结果见 [正式配对账本](logs/formal-baseline-pairing.jsonl)。
- 两次独立冷启动复验的四组全精度预热向量逐元素相等，最大绝对差为 0。四组预热 SHA 与正式 RUA 相同，双 PNG 字节相同。见 [复验比对](logs/independent-frozen-replays.jsonl) 和 [预检/正式对账](logs/preflights-vs-rua.jsonl)。
- 最早的预检保留在 `results/frozen-initial-audit`。它的八维公开状态和双路 RGB 解码像素与正式 RUA 逐元素相同，PNG 压缩字节和全精度预热摘要有差异。该次未归档全精度状态向量，其差异未能定位到具体内部状态分量。最终基线配对只用正式记录比较固定向量、复位摘要、预热摘要、八维状态、RGB 原始像素哈希和物理配置。
- RUA 变体保持同场公开状态输入并使用本地生成的绝对目标调节和反馈循环。官方 OpenRUA 基准运行时、JustRUA 原始模型/接口、以及换机器人后的表现在本批无相应正式结果。OCE 独立求解组单独由主控核验。方法、人工预置和训练依赖见 [METHODS.md](METHODS.md)。

## 复跑

在本目录运行以下命令。用新输出目录开始整组复跑，或保留已有 result.json 后续跑缺失案例。完成文件按案例子目录组织。未完整退出的案例目录先移到本目录内单独归档。

```bash
bash run.sh smoke --out results/replay-physics-smoke
OCE_VLA_PYTHON=.fast/bin/python bash run.sh vla --device cpu --smoke --out results/replay-vla-smoke --turns 2
OCE_VLA_PYTHON=.fast/bin/python bash run.sh vla --device cpu --out results/replay-vla --wall-seconds 900
nohup bash start_rua.sh > logs/replay-rua-server.log 2>&1 </dev/null &
curl -q --noproxy '*' -fsS http://127.0.0.1:18931/health
bash run.sh rua --smoke --out results/replay-rua-smoke --turns 2
bash run.sh rua --out results/replay-rua --turns 14 --wall-seconds 900
```

本地服务需返回 `{"status":"ok"}` 后启动 RUA。初始和逐决策 RGB、动作、执行反馈、成功谓词、时序与摘要在各例的 `rgb/`、`trace.jsonl` 和 `result.json`。完整权重路由与逐文件哈希见 [weight-downloads.jsonl](logs/weight-downloads.jsonl)，资产与安装来源见 [PROVENANCE.md](PROVENANCE.md)。[独立物理 smoke](results/smoke-physical-fixtures/libero_spatial-1-3/result.json)、[VLA smoke](results/smoke-vla/libero_spatial-1-3/result.json)、[RUA smoke](results/smoke-rua/libero_spatial-1-3/result.json)、[资源采样](logs/resources.tsv) 均可复核。
