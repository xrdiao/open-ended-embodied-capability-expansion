---
name: go2-floor-region-navigation
description: 用公开 Go2 机载 RGB-D 识别有色圆形地面区，组合局部路线筛查、速度步态与停稳核验。支持单目标和按调用方顺序组合多目标。
---

# Go2 机载地面目标导航

给定目标 ID、颜色和停稳时间，程序用同时间戳 RGB-D 与本体外参构建局部平面上的有色区域，通过机载 LiDAR、RGB-D 与足底接触筛查短程运动。支持 green、blue、purple。竖直同色标记仅用于提示搜索方向。接触里程计的局部坐标在启动时锚定。输入目标与物理确认均依赖当前观测。

## 准备

在授权 Go2 工作区中使用公开具名力矩桥接及 `robot/go2.xml`。每个仿真实例只运行一个控制调用者。使用工作区正式或练习启动入口，并加载该实例的 `ros_env.sh`。需要 Python 3.12、rclpy、ROS 消息、MuJoCo、NumPy、SciPy、Pillow、ONNX Runtime 1.23.2 及 OMPL 2.0.1。依赖可装到任务工作区 `deps/`。OMPL 用 `terrain-footprint-planning/requirements-linux-x86_64-cp312.txt` 校验安装。

按照 [Go2 粗糙地形力矩步态](../go2-rough-effort-locomotion/SKILL.md) 将固定版本的 `policy.onnx` 和 `policy.onnx.data` 放在任务工作区 `work/assets/`。入口通过 RobotContext 验证两个 SHA-256。保留原始上游权重及声明的 50 Hz 输入顺序。

配置 `backend: wty` 可使用 [WTY Go2 CTS](https://github.com/yryr101/wty_go2_rl_gym/tree/004304b8b77bf31461bc4910dc77e0432b492362) 的 MuJoCo 部署权重。将 `deploy/pre_train/go2/go2_cts_150k.pt` 保存为任务工作区 `work/assets/wty/go2_cts_150k.pt`，使用 CPU Torch 2.7.1。加载前校验的 SHA-256 为 `3e102d0d5e69aebd25e071bcdd87637596561111f924b160ed5ceb0d5c70f400`。适配层复用上游的 45 维观测顺序和 12 关节输出顺序，根据 50 Hz 力矩桥调整 PD 增益并限制关节目标变化率。该选项在正式仿真中验证了部分接近，稳定到达仍待验证。


```bash
source ./env.sh
source ./ros_env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/skills/go2-floor-region-navigation:$PWD/skills/go2-onboard-gauge-inspection:$PWD/skills/go2-rough-effort-locomotion:$PWD/skills/terrain-footprint-planning:$PWD/skills/robot-skill-runtime:$PWD/skills/robot-task-harness:$PWD/deps"
python -B skills/go2-floor-region-navigation/run_navigation.py evidence/NEW_ATTEMPT work/goals.json
```

配置需要 `task_id` 和非空的 `goals`。每个目标含有唯一的 `identifier` 和 `color`，可选 `dwell_s`，默认 0.8 秒。可用 `sim_s` 和 `wall_s` 设置单目标时限，并按应用调整 `speed`。从已授权练习入口启动时加 `--practice`，使结束时调用对应的关闭脚本。每次运行使用新的证据目录。以 `motion.json` 查看目标调用，以 `stop.json`、`execution.json` 和 `driver-stop.log` 核验停止效果。

## 独立调用与组合

- `detect_regions(sample, color, support_height)` 接收 `observe.frame()` 返回的源时戳 RGB-D、标定和局部机身位姿。输出按观测面积排列的 `FloorRegion`。区域提供局部边界和 `signed_margin(xy)`。计算得到的轮廓只覆盖当前可见片段，且随接触里程计漂移。
- `Navigator(io, policy, emit).navigate(Goal(identifier, color), sim_s=..., wall_s=...)` 使用已授权 `Go2IO`。同一个 Navigator 支持顺序组合，各次调用从当前机载反馈求目标及路线。步态接口需要 `kp`、`kd` 与 `target`。`Go2RoughPolicy` 自带高程参数，本配置用接触支撑高度支持近似平面速度控制。路线仍用观测高程和足迹判断。
- `reached` 返回时需有机身投影处在观测轮廓内，连续满足倾角、线速度、角速度、载荷与高度判据。返回阶段仍持有控制调用，调用者须立即进行下一次调用或停止。典型失败有 `target_unobserved`、`blocked` 和反馈或姿态异常。异常后取新观测核验控制状态，依公开停止接口处置。
- 材质与环境光变化时按调用环境复核 HSV 范围、按观测尺度调整目标适配。横向扫掠、足底支撑和停止通过公开传感器筛查。过程中的非足部接触需单独评价。

## 证据范围

通过独立合成输入测试了有色地面轮廓、抬高同色区域拒绝，以及内外区域和连续停稳阈值。正式 ROS 观察确认了圆区识别、步态接入、短距离朝目标运动和关停审计。完整多目标导航和失稳后的物理稳定性仍需实机或仿真闭环证据。见 `evidence/validation.json`。
