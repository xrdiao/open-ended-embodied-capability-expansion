---
name: assess-relative-endpoint
description: 离线核验单个有符号运动轴在终点采样窗口内是否到位并趋稳。
---

# 相对运动终点核验

`skill.assess_endpoint` 用于离线核验具有数值终点的单阶段运动，例如沿固定轴平移或绕固定轴转动。调用方提供同一测量系中的阶段起点和终点窗口。函数返回 `EndpointAssessment`。

`phase_start`、有符号的 `target_delta` 和 `samples` 中的各位置采用同一轴、同一参考系、同一单位。可用米或厘米，也可用度或弧度。角位置须先解缠。窗口中的每个样本是 `(timestamp_s, position)`，时间戳严格递增，与 `checked_at_s` 使用同一时钟，单位为秒。传入当前阶段末尾所观察的完整待核验窗口。

调用方设置 `min_duration_s` 和 `max_gap_s`，单位为秒，均须大于零。窗口跨度用首末样本时间计算，`max_gap_s` 同时限制相邻样本间隔和末样本距核验时刻的时长。`position_tolerance` 和 `max_excursion` 与位置同单位，`max_sample_speed` 的单位为位置单位每秒，三者均须非负。

至少两个样本、覆盖时长充足且采样间隔与末样本新鲜度达标后，函数核验整个窗口的最大绝对误差、位置峰峰差、相邻样本的最大绝对平均速度。单个位置误差为 `(position - phase_start) - target_delta`，返回值保留末样本误差的符号。各阈值接受等号。

- `pass` 表示窗内三项读数都符合调用方阈值。
- `fail` 表示窗口覆盖有效且至少一项读数越限，`reasons` 给出越限原因。
- `insufficient` 表示采样覆盖不足，四个测量结果字段为 `None`，`reasons` 给出原因。非有限数值、非法阈值、乱序、重复或未来时间戳抛出 `ValueError`。

## 调用例

```python
from skill import assess_endpoint

result = assess_endpoint(
    phase_start=3.0,
    target_delta=-0.75,
    samples=[(6.0, 2.28125), (6.5, 2.25), (7.0, 2.25)],
    checked_at_s=7.0,
    min_duration_s=1.0,
    max_gap_s=0.5,
    position_tolerance=0.0625,
    max_excursion=0.03125,
    max_sample_speed=0.0625,
)
assert result.status == "pass"
assert result.final_error == 0.0
```

## 证据和推断

- `legged` 第一段的 `HOLD` 成功返回后，记录仍以未到目标结束。第二段 `FINAL` 同时给出相对起点的终点误差、残余速度和停稳漂移。这支持分别核验到位和停稳。
- `wheeled` 的 `REVERSE_START` 与 `REVERSE_STOP` 支持用倒退阶段自己的基准位置核对有符号位移。`CONTACT` 出现时仍有速度，倒退刚开始时的静止读数也无法证明倒退完成。最终的 `RESULT` 同时记录运动量和编码器稳定性。
- 窗口跨度、采样间隔、使用窗内全体位置核对目标、用相邻位置估计绝对平均速度，均为根据记录作出的实现推断。公开记录只报告部分端点信息，无法重建本函数所需的窗内样本，也无法确定通用阈值。测试使用从两类记录提炼的合成情形，覆盖静止但离目标很远、阶段基准或方向错误、单点命中目标以及短时漂移回归等反例。

## 何时不可用

只有指令确认、事件标志或单次读数时，无法核验数值终点已停稳。使用该函数前须确认测量有效，位置单位、正向、参考系和角度展开一致。里程计打滑、传感器卡值、时间戳伪更新、分辨率不足以及采样间的运动都可能让测量结果偏离实际状态。标量判定的适用范围限于被测轴与所给窗口，接触、侧向偏差、机体姿态和全身静止需要各自的证据。这里验证的是两类练习共有的离线判定方法，跨本体控制能力未经过验证。
