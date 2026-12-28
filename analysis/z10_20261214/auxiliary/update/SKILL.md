---
name: assess-relative-endpoint
description: 离线核验单个有符号运动轴的观测终点与停稳窗口。
---

# 相对运动终点核验

`skill.assess_endpoint` 用于沿固定轴平移、绕固定轴转动，或核验沿已知方向定义的标量距离。它返回 `EndpointAssessment`。本次更新保留原入口和已有入参，增加可选的 `final_position`。动机是保留末次实测位置能支持的结论，即使公开记录缺少可用于核验停稳的时间窗口。

## 输入和返回值

`phase_start`、有符号的 `target_delta`、`samples` 中的位置及可选 `final_position` 使用同一轴、正向、参考系及单位。例如平移用米或厘米，转动用度或弧度。角位置由调用方先解缠。距离随接近而减小时，`target_delta` 为负。误差计算为 `(position - phase_start) - target_delta`。

`samples` 是当前阶段末尾待核验窗口内按时间严格递增的 `(timestamp_s, position)`。时间戳和 `checked_at_s` 使用同一时钟，单位为秒。核验停车时，窗口应来自停车后的观测时段。若有独立的 `final_position`，调用方须确认它确属同一待核验终点且测量有效。它可以没有自己的时间戳，此时若核验时刻也未知，显式传入 `checked_at_s=None`。缺少窗口时传入空序列。

`min_duration_s` 和 `max_gap_s` 均为正数，单位为秒。前者限制首末样本的最小时间跨度，后者限制相邻样本的最大间隔及末样本的最大年龄。`position_tolerance` 和 `max_excursion` 使用位置单位，`max_sample_speed` 使用位置单位每秒，三者均须非负。阈值接受等号，由调用方按测量条件和任务要求设定。

- `pass` 要求至少两个窗口样本，时间覆盖达标，且所有样本到位、峰峰差和最大相邻区间平均速率达标。另提供了 `final_position` 时，该观测也须在位置容差内。
- `fail` 表示有足够的观测判定某项超限。窗内越限沿用旧版判定。独立末次位置越界时，即使窗口缺失，也返回 `outside_tolerance` 并保留采样不足的原因。
- `insufficient` 表示窗口无法判定且当前调用没有独立末次位置越界证据。末次位置在容差内时可报告有符号误差，停稳结论仍需有效窗口。
- 提供 `final_position` 时，`final_error` 对应该位置，否则沿用窗口末样本误差。其余三个指标只描述覆盖有效的窗口，覆盖不足时均为 `None`。非有限数值、非法阈值、乱序、重复时间戳和已知核验时刻之后的样本抛出 `ValueError`。

## 调用例

```python
from skill import assess_endpoint

limits = dict(min_duration_s=1.0, max_gap_s=0.5,
              position_tolerance=0.0625, max_excursion=0.03125,
              max_sample_speed=0.0625)
settled = assess_endpoint(
    3.0, -0.75, [(6.0, 2.28125), (6.5, 2.25), (7.0, 2.25)],
    checked_at_s=7.0, **limits,
)
assert settled.status == "pass"

single = assess_endpoint(
    3.0, -0.75, [], checked_at_s=None, final_position=2.5, **limits,
)
assert single.status == "fail"
assert single.final_error == 0.25
assert single.peak_sample_speed is None
```

## 公开记录回放

在 sysu 离线分别运行了 `previous/skill.py` 和更新后的模块。两份新增记录采用 `FINAL.initial_center_distance_m` 作为同一距离轴的基准。有符号位移取索引要求的剩余距离（换算为米）减去该基准，位置容差也按索引换算。只使用记录已经给出的时间和位置。

旧版诊断调用把各记录最后两条 `DRIVE` 的 `elapsed_s`、`center_distance_m` 作为样本，将第二条的时刻用作**该窗口**的核验时刻。演示用的最短跨度为 1.0 s、最大间隔为 1.1 s、峰峰差上限为 0.025 m、相邻平均速率上限为 0.025 m/s。这些参数仅用于比较输出，公开记录未给出对应的停稳验收阈值。新版使用同样的调用复核兼容性。终点调用单独使用 `samples=[]`、`checked_at_s=None` 和 `final_position=FINAL.center_distance_m`。

| 索引键 | 旧版与新版的停车前窗口 | 新版的独立终点 |
| --- | --- | --- |
| `mobile_1` | 71.89 s 和 72.89 s 均为 1.3496 m，指令均为 0.180 m/s。两版都返回 `fail / outside_tolerance`，误差约 +0.9496 m、峰峰差与相邻平均速率均为零。 | 末次位置 1.3496 m，返回 `fail`，误差约 +0.9496 m，原因含 `outside_tolerance`、`too_few_samples`、`missing_check_time`。 |
| `mobile_2` | 7.54 s 和 8.55 s 分别为 0.4352 m 和 0.4127 m，指令仍为 0.033 m/s 和 0.020 m/s。两版都返回 `pass`，末样本误差约 +0.0127 m、峰峰差约 0.0225 m、相邻平均速率约 0.02228 m/s。 | 末次位置 0.4108 m，返回 `insufficient`，误差约 +0.0108 m，原因是 `too_few_samples` 和 `missing_check_time`。 |

两份记录都给出了 `STOP_COMMAND` 及无时间戳的 `FINAL`。后者都报告线速度和角速度为零以及 `settled_scans=4`。记录缺少四次扫描各自的时刻与距离，因此无法核验窗口跨度、采样间隔、新鲜度、峰峰差及相邻平均速率。旧版对缺少核验时刻的调用抛出 `ValueError`。用最后已知的 `DRIVE` 时刻作为诊断调用的时钟、传入空窗口时，两份均为 `insufficient / too_few_samples`，且未报告末次位置误差。停车前的 `pass` 只适用于表中两条样本及演示阈值。第一份的恒定距离和非零指令也只说明记录中未见该距离减少，无法诊断停滞原因。

## 证据、推断与失效条件

- `legged` 的首段在 `HOLD` 成功后仍报告未到目标，次段同时报告到位误差、残余速度及停稳漂移。`wheeled` 在倒退阶段分别记录起点和止点，倒退起点已有静止读数，最终同时报告完成量和编码器稳定性。它们支持分别核对阶段基准、到位和停稳。
- `mobile_1` 和 `mobile_2` 显示同样的停稳摘要可以伴随越界或带内的末次读数。由这些记录推断的规则是，可信的末次越界足以否决到位，单个带内读数仍需时间覆盖才能判定停稳。要求窗内全体读数达标、限制采样间隔及用位置差估计相邻平均速率都属于实现推断。公开记录没有给出可通用的阈值或完整的停稳样本。
- 接触标志、零速指令、无时间戳的汇总或停车前样本无法支撑停车窗口判定。指令速度和位置差估计的平均速率分别描述不同量。传感器卡值、时间戳伪更新、里程计打滑、测量系变化及采样间未观测运动都可能使判定偏离实际状态。适用范围限于被测标量及其观测窗口。接触、姿态、侧向运动和全身静止需要各自的证据。本次只验证了离线观测判定。
- 在 `/work` 运行 `python3 test_skill.py`。测试保留上版用例，另以合成数据复现两种移动记录的证据结构，并核验不新鲜样本、过大间隔、末次读数与窗口冲突等反例。
