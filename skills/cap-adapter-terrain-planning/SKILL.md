---
name: cap-adapter-terrain-planning
description: OMPL 2.0.1 SE(2) 几何路线；使用既有定向足迹和地形判据，不提供动态控制。
---

# 统一能力入口（主控适配）

复用 terrain-footprint-planning 原算法，不改其实现。按 terrain-footprint-planning/SKILL.md 的锁文件准备工作区依赖。footprint 输入 half_length_m、half_width_m、max_span_m；根据当前本体和已验证能力设置。start、goal 与 map 必须在同一局部坐标系和 epoch。

使用 `./cap describe cap-adapter-terrain-planning` 取得签名，通过 `ctx.call("cap-adapter-terrain-planning", goal, ...)` 调用。有效返回仅证明声明的组件效果。准入由独立练习证据决定，不等价于完整导航成功。
