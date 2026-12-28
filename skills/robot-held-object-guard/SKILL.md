---
name: robot-held-object-guard
description: 用连续具名触觉和独立的带源时间物体观测核验夹持、离开支撑面和携带状态，可复用到需要跨调用持物的机器人任务。
---

# 物体持有状态核验

`held_effect.py` 提供 `Dwell` 与 `HeldCondition`。它们只消费公开测量。本组件不选择目标、生成机械臂动作或停控。

```python
from held_effect import HeldCondition
guard = HeldCondition(source_plane_m, (thumb_regions, opposing_finger_regions))
guard.touch(tactile_stamp_ns, force_by_name)
guard.see({
    "stamp_ns": camera_source_stamp_ns,
    "associated": measured_object_matches_held_object,
    "bottom_lower_bound": supported_frame_object_bottom_lower_bound_m,
})
decision = guard.check(current_source_clock_ns)
carry_allowed = guard.promote(current_source_clock_ns)
```

创建条件前，从当前观测确认物体身份、支撑面和接触区域。触觉与相机用真实源时间关联。处理延迟不会把相机帧的时间改成处理时刻。物体关联和底面界限由调用方从点云测量给出，手部 FK 可作为关联搜索的范围。默认验证离支撑面至少 4 cm 且独立验证持续至少 0.10 s。接触超时、关联失效、时间倒退或未知视野均应由动作控制者处理。

同一实例随试抬、空闲和搬运留存。调用方把判定接入共享运行时 `ctx.watch`，并在每次控制周期使用当前判定暂停或中止相应动作。释放使用独立的接触分离、容器几何和物体静止反馈验收。失效锁存以后，恢复过程先确认机器人和物体的新公开状态，再创建新持有区间。不得用一次成功标志恢复已中断的持有。

依赖为 Python 标准库。本轮验证覆盖阈值、跨帧持续时间、摄影处理延迟、过期和倒退观测、失效后拒绝恢复表观成功。G1 仿真用 RGB-D/触觉复用此组件，验证物体离桌及空闲夹持失效后阻止后继动作。范围与真实测试结果见本次 task_003 的执行证据。此组件的验证不涵盖不同本体或托盘放置成功率。
