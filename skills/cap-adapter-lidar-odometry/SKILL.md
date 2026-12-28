---
name: cap-adapter-lidar-odometry
description: KISS-ICP 1.3.0，瞬时 XYZ 帧到局部位姿估计，退化与 epoch 变化显式返回。
---

# 统一能力入口（主控适配）

复用 lidar-scan-odometry 原算法，不改其实现。从当前公开标定提供 base_from_sensor；同一个 ctx 持续接收递增时间戳的 XYZ 帧。准备依赖：按 lidar-scan-odometry/SKILL.md 的锁文件安装到工作区 deps。

使用 `./cap describe cap-adapter-lidar-odometry` 取得签名，通过 `ctx.call("cap-adapter-lidar-odometry", goal, ...)` 调用。有效返回仅证明声明的组件效果。准入由独立练习证据决定，不等价于完整导航成功。
