#!/usr/bin/env python3
"""Build the worker's paired baseline report from scored rollouts."""
from pathlib import Path
import json

METHODS = ("vla", "rua")
CASES = [f"libero_{suite}-0-{init}" for suite in ("spatial", "object") for init in (0, 1)]
MATCH_FIELDS = ("init_file_state_sha256", "fixed_state_sha256", "start_state_sha256",
                "initial_robot_state", "language", "physics", "physical_budget")
REASONS = {"success": "官方谓词判真", "physical_budget": "物理预算耗尽",
           "decision_budget": "决策预算耗尽", "wall_budget": "壁钟预算耗尽",
           "solver_done": "模型结束"}


def read(method, case):
    path = Path("results") / method / case / "result.json"
    return json.loads(path.read_text()) if path.is_file() else None


def cell(row, method, case):
    if row is None:
        return "缺测，尚无结果"
    if row["status"] != "complete":
        return f"[缺测，{row['status']}](results/{method}/{case}/result.json)"
    verdict = "成功" if row["success"] else "失败"
    reason = REASONS.get(row["terminal_reason"], row["terminal_reason"])
    return (f"[{verdict}](results/{method}/{case}/result.json)，{reason}，"
            f"{row['physical_steps']} 步 / {row['decisions']} 决策 / {row['wall_seconds']:.1f}s")


def image_hashes(row):
    return {camera: image["rgb_sha256"] for camera, image in row["initial_images"].items()}


print("# Franka Panda LIBERO 配对基线闭环\n")
print("同一 sysu 仿真。Spatial 任务 0 和 Object 任务 0 各用固定初态 0、1，分别限 220 和 280 个物理控制步。每次控制为一次 env.step，控制周期 20 Hz，MuJoCo 步长 0.002 秒。预热 10 步不计入物理预算，独立 smoke 不计分。每步调用原始 LIBERO 谓词。\n")
print("| 冻结条件 | SmolVLA | 本地 RUA 变体 | 初态与观察 |")
print("| --- | --- | --- | --- |")
accepted = {m: [] for m in METHODS}
unresolved = 0
for case in CASES:
    a, b = (read(m, case) for m in METHODS)
    different = []
    both = a and b and a["status"] == b["status"] == "complete"
    if both:
        different = [key for key in MATCH_FIELDS if key not in a or key not in b or a[key] != b[key]]
        if image_hashes(a) != image_hashes(b):
            different.append("RGB")
    match = ("逐项相同" if not different else "不一致，" + "、".join(different)) if both else "待配对"
    if not both or different:
        unresolved += 1
    else:
        accepted["vla"].append(a)
        accepted["rua"].append(b)
    print(f"| {case} | {cell(a,'vla',case)} | {cell(b,'rua',case)} | {match} |")

print("\n## 分母与运行时间\n")
names = {"vla": "SmolVLA", "rua": "本地 RUA 变体"}
for method, records in accepted.items():
    n = len(records)
    wins = sum(r["success"] for r in records)
    score = f"{wins}/{n}（{100*wins/n:.0f}%）" if n else "无有效配对分母"
    steps = sum(r["physical_steps"] for r in records)
    turns = sum(r["decisions"] for r in records)
    wall = sum(r["wall_seconds"] for r in records)
    predict = sum(r["policy_wait_seconds"] for r in records)
    print(f"- {names[method]}，计划 4 例，计入 {n}，成功 {score}。{steps} 个物理控制步，"
          f"{turns} 次决策，合计 {wall:.1f} 壁钟秒，其中 {predict:.1f} 秒用于模型决策。")
    if records and records[0].get("model_setup_seconds"):
        print(f"  正式进程另用 {records[0]['model_setup_seconds']:.1f} 秒加载模型和处理器。")

print()
print("""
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
""".strip())
raise SystemExit(int(bool(unresolved)))
