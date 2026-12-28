---
name: go2-rough-effort-locomotion
description: 将 Isaac Lab Go2 粗糙地形速度策略接入公开具名力矩控制，支持已有里程计或由机载反馈估计的局部位姿，并接入观测派生的高程查询。
---

# Go2 粗糙地形力矩步态

`policy.py` 提供 `Go2RoughPolicy(graph_path)` 和 `leg_major_effort(target, state)`。适用于本项目公开 ROS Go2/MuJoCo 仿真接口。调用者负责感知测绘、路径、起立、停靠、看门狗和安全停止。

## 来源与输入

- 策略使用 [IsaacSim_pretrained_models 的 unitree_go2_rough](https://github.com/tatsuya-ogawa/IsaacSim_pretrained_models/tree/0af4c8bfd2d049e67ba99886c5e35d3e926a8248/unitree_go2_rough)。将 `exported/policy.onnx` 和 `exported/policy.onnx.data` 放在同一目录。策略版本根据发布方环境配置固定。
- 权重 SHA-256 为 `a2a7a5a3ba44a52719f741cda8d7ceb2e44a41c9032cde921133be901ae4c41b`（图）和 `48c2e1ea4fb3cad2acc36ce2989cea9ac674c1ccd1e93544611860a673237e3e`（张量）。CPU 支持 ONNX Runtime 和已有 NumPy Gemm/ELU 后端。
- 50 Hz。策略接受世界位置 `pos`、机体系到世界系旋转 `rot`、机体系线速度 `v` 和角速度 `omega`、具名位置 `q` 和速度 `dq`、本体速度及偏航速度指令 `command`，以及向量化的世界平面点高程回调 `height(xy)`。(q,dq) 按 hip、thigh、calf 分组，每组依次为 FL、FR、RL、RR。
- 观测包含上一动作和 187 维高度扫描。按 [Isaac Lab v2.3.1 的网格实现](https://github.com/isaac-sim/IsaacLab/blob/v2.3.1/source/isaaclab/isaaclab/sensors/ray_caster/patterns/patterns.py)，训练配置的 `ordering: xy` 展开后 x 变化最快。构造扫描时保留这一顺序。
- `policy.target(state, command, height)` 返回同策略顺序的 12 路关节目标。`leg_major_effort(target, state)` 返回 ROS 接口期望的逐腿执行器名和力矩，单位为 N·m。调用者仍应执行本工作区公开力矩边界及时间戳约束，每个实例单独维护上一动作。

## 现场验证与边界

用公开 RGB-D 拟合水平踏面并闭环倒向上阶，2026-12-06 的 Go2 仿真验证已通过 8–10 cm 的连续上升级差，并走到上层平台的目标范围。位置和航向由公开里程计反馈闭环产生。近目标低速存在死区，停靠阶段需要匹配速度指令与站立交接。正向跨首级和错误的扫描展开顺序曾在该验收条件下失稳。背向运动也需要持续控制横向误差。验证适用范围为仿真，接触状态和可通行性取决于当前测绘与机器人动力学。

## 机载接口适配

优先检查当前公开接口。已有合格里程计时可直接供给策略。仅有机载传感器时，使用下面的候选组件。模型和传感器标定均来自当前工作区。Python 3.10+、NumPy 和 SciPy 用于估计与走廊，MuJoCo 仅用于公开 Go2 本体正运动学（FK）。历史机载执行使用 Python 3.12 和 ONNX Runtime 1.23.2。

| 入口 | 输入和输出 |
| --- | --- |
| `Go2FootKinematics(model_path, joint_names, foot_geom_names)` | 传入公开本体 MJCF、具名关节及按力传感器顺序排列的四个球形足端几何。`feet_body(q)` 返回本体坐标系足端球心，`radii_m` 为对应半径 |
| `ContactOdometry.update(t, feet_body=…, foot_radii_m=…, force_n=…, omega_body=…, accel_body=…, joint_velocity=…)` | 同一源时刻的足端、法向力、本体系 IMU 与关节速度。返回初始局部系下的位姿、速度、足底位置、接触掩码和持续支撑数 |
| `fit_support_corridor(points, support_mask, sections=…, lateral_limit_m=…, min_width_m=…)` | 当前观测在重力对齐、本体航向坐标系下的点云和候选可支撑点掩码。返回两处走廊中心、宽度、航向，数据不足时返回空值 |
| `image_yaw_error_rad(u, cx, fx)` | 对齐的前视相机中目标像素和当前内参。返回偏航误差提示，光学 x 向右、机身偏航向左为正 |

从当前任务接入时，按真实源时戳配对 IMU、关节和足底力，按消息具名顺序映射并应用 IMU 外参。先在静止、有多足支撑时初始化局部系。将估计的 `position`、`rotation`、`velocity_body` 分别填入策略的 `pos`、`rot`、`v`，其余按上节准备。用同一局部系的本次 RGB-D 和 LiDAR 生成 `height(xy)`，逐次调用 `target()` 与 `leg_major_effort()`。例如在调用方的导入路径中加入本目录后使用下列片段。

```python
from contact_odometry import ContactOdometry, Go2FootKinematics
from onboard_guidance import fit_support_corridor, image_yaw_error_rad
from policy import Go2RoughPolicy, leg_major_effort
```

候选走廊须用当前点云区分支撑面、台阶边缘与障碍，并按本次本体足迹和净空检查。截面取宽、障碍裕量和观测距离按当前平台与传感器选择。定位丢失、接触不足或观测过期时，由调用方判断是否重新观测或安全停止。局部高度无可靠观测时先补观测。源时间重置或跨长间隔时重新初始化，单足和同时滑移可能产生漂移，足力本身无法识别接触对象。悬空时仅做短时有界速度传播，`continued_support_count` 为零时不应据此保证位置精度。像素误差可用于提前对准表盘，停靠后优先维持同一策略状态并用足底力和本体反馈核验停稳。具体采证、读表和主动停止由本次任务编排。测读可调用 [指针表盘测读](../analog-gauge-reading/SKILL.md)。

2026-12-06 机载 Go2 仿真的原始适配在最终一次执行中调用现有步态 2,987 次，完成核心巡检及双帧采证。现场记录包括多次失稳、局部路径受阻和转向导致的站立失败。正式独立验收未通过，有安全和定位限制；机载结果不证明全程禁碰。这里提取的是原运行 `motor_align.py` 与 `perception_align.py` 的可复用部分。初始化、坏输入拒绝、支撑缺失标记和接口拆分是本轮改进。新公共模块只做离线验证，尚无复测、真机或跨机器人闭环验证。

## 统一关节目标流（候选）

使用 `ctx.open("go2-rough-effort-locomotion", {"epoch": epoch}, inputs={"graph_path": graph_path})`。在同一观测 epoch 内保留流实例，逐帧调用 `step(observation)`，最后调用 `close()`。构造器校验工作区内固定版本的 ONNX 图和配套张量。

- 观测提供递增的源 `stamp_ns`、`epoch`、`pos`、`rot`、`v`、`omega`、`q`、`dq`、本体速度 `command` 和当前实测近似平面支撑高度 `support_height_m`。顺序与已有 `policy.py` 一致。
- 返回同一源时戳和 12 路 `joint_targets_rad`。调用方负责净空、支撑、最新具名执行器回读、力矩发送及停止审计。
- 适用范围为近似平面支撑下的目标推理和回放。统一入口已在公开 ROS 练习中输出目标，连续平移与停稳仍待验证。运动期间应依据实际指令回读审计传输，静止时延测量的适用范围为该探针工况。
