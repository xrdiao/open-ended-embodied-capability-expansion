---
name: g1-dex3-cylinder-preshape
description: 从当前公开 G1-with-hands 状态及机载观测到的竖直圆柱尺寸生成 Dex3 三指抓型候选，并检查闭合中的持续对向接触。
---

# G1 Dex3 圆柱抓型

依赖 NumPy、SciPy 和 MuJoCo 3.3.7。将该 Skill 目录放入 Python 模块搜索路径。使用公开的带手 G1 MJCF、interface.json 的执行器元数据及当前具名关节位置。处理桌面上近竖直的圆柱，支持半径 0.010–0.080 m、高度 0.040–0.200 m。每次根据观测的形状和尺寸生成候选。

```python
from dex3 import CylinderPreshape, OpposingContact

skill = CylinderPreshape(public_model_path, interface_metadata["actuators"])
candidates = skill.candidates(observed_positions_by_actuator,
                              radius_m=observed_radius, height_m=observed_height,
                              side="auto")
```

`side` 可选 `left`、`right` 或 `auto`。自动模式比较可用双手的几何候选，仍需用本次目标位姿、当前站位和腕部可达性选择执行候选。输出中 `center` 为圆柱中心相对于 wrist-yaw link 的三维位置，`roll` 为腕部局部 x 轴转角（rad），`joint_targets` 按执行器名称给出张手、闭合和有界夹持目标。候选还带预期接触、净空、对向性和评分。空列表时重新观测或替换抓型。原低层 `preshape.search` 接口可直接接收 MJCF 顺序的 qpos。

执行臂部 IK、整机避碰和试抬前，独立检查可达性和支撑状态。闭合时将选中候选和本体适用的触觉阈值传给接触检查器。

```python
check = OpposingContact(selected_candidate, min_force_n=validated_threshold_n)
contact = check.update(source_stamp_s, observed_contact_force_by_region)
```

每次新闭合创建一个检查器。具名区域示例为 `right_thumb_2`、`right_middle_1`。只有预期拇指与对应食指或中指均达到阈值并连续保持规定时间，才返回 `opposing_contact`。同时保留高低力、持续时间和缺失反馈状态。单侧接触返回 `reobserve_or_retry`。对向接触仅作为进入进一步验证的条件，真实夹持和抬升仍须通过物体相对手部与支撑面的观测确认。

原抓型入口曾用于右手原地抓取。新增具名入口与接触检查验证覆盖不同尺寸、双手、单侧接触和反馈中断，范围是公开模型运动学及输入回放。斜腕路径、左手闭环抓取、持物行走和真机执行仍需独立验证。
