---
name: go2-passive-floor-region-inspection
description: 用控制禁用时的 Go2 前视和下视配对 RGB-D 获取地面圆区图像，校正后绑定人工读数，并通过公开反馈审计停机。
---

# Go2 静态地面圆区读数

适用于启动后保持控制禁用的 Go2 ROS 仿真。采集前视、下视的同源 RGB、光学深度和内参，以配对本体姿态及相机外参投影。在近期足底和相机观测附近估计局部支撑面，复用地面圆区组件筛选和正射校正。核对每个颜色时需要至少两张不同源时刻的清晰图像。颜色几何或筛选器通过本身无法确认读数。应省略遮挡、越出视野或数字不完整的颜色。

`main_flow.py` 是含采集、ROS 停止审计和源帧绑定提交的正式入口原件。启动和终止由当前公开工作区的驱动包装器管理，先加载任务环境，启动后加载该实例的 ROS 环境。调用者提供输出目录与公开启动回执的 run ID。读取使用 `go2-onboard-gauge-inspection` 的公开采样和停机审计、`go2-rough-effort-locomotion` 的接触里程计与本体正运动学，以及 `go2-ground-region-reading`。调用 `--review` 模式写入当前 run 的读数 JSON。原件的 TaskHarness 停机回调曾因证据参数类型失败。本轮使用实测停机文件和驱动回执完成了会话对账，工作区的修正版通过了导入和语法检查。

统一入口 `entry:run` 支持离线回放或获准练习，接收 `goal.colors` 和当前工作区内由采集生成的 `inputs.manifest`。可选 `inputs.reviews` 中每个颜色提供 `reading` 整数和 `sources` 帧标识列表。返回配对检测、正射图、已绑定数值和对应帧。覆盖不完整时返回 degraded，错配颜色时返回 rejected。候选组件准入要求仍适用。

```bash
source ./env.sh
cap call go2-passive-floor-region-inspection --goal @work/goal.json --inputs @work/inputs.json --candidate
```

静态流程在正式仿真中确认一个有清晰标记的颜色，验证停控、具名力矩归零、物理静止和驱动关闭。只有部分颜色达到读数条件。遮挡与视野需要独立验证的换视点能力。入口保留 candidate，尚无独立签名的准入凭证。
