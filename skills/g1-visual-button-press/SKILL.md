---
name: g1-visual-button-press
description: 通过 G1 29 DoF 的机载 RGB-D、局部里程计和低层关节控制，跟随黄色标识并用固定腕端按压有反馈灯的红色按钮。
---

# G1 视觉跟随与按钮按压

适用于单个红色竖直按钮、附近有可见指示灯、平地且可从按钮正面接近的 G1 29 DoF 仿真。输入为同步 RGB-D、相机内参、机载 TF、局部里程计和 SDK2 LowState。低层仅通过带 CRC 的 29 路 PR 模式设定值驱动。

从授权工作区根目录运行。需要公开 G1 模型、仿真启停脚本、工作区 SDK2、ROS 2、NumPy、SciPy、Pillow、MuJoCo、PyYAML、ONNX Runtime，以及工作区 `artifact-cache/` 内经校验的 Unitree 速度模型和部署配置。

```bash
bash skills/g1-visual-button-press/run.sh button evidence/button-test
bash skills/g1-visual-button-press/run.sh combined evidence/combined-test
bash skills/g1-visual-button-press/run.sh formal evidence/attempt --seconds 360 --hold 15
```

每次运行使用新的证据目录。练习模式由工作区提供的公开练习模型启动。正式运行使用任务接口分配的仿真。启动器在退出时调用配套停止接口，并保存 `stop.json` 和 `status-after.json`。检查结果、相机帧和停止状态。

- 复用授权快照 `g1-rgbd-yellow-marker-follow` 的本机 SDK2、Unitree 步态及移动目标停留判定。步态权重来自 [Unitree RL Lab G1 29 DoF 速度策略](https://github.com/unitreerobotics/unitree_rl_lab/tree/4960b84732b0c2ec593dccbfe963fda1bcd7b1e3/deploy/robots/g1_29dof/config/policy/velocity/v0)。
- `button_vision.py` 根据红色连通域的 RGB-D 点估计按钮表面及朝向，在同一局部坐标系检查附近绿色指示灯。
- `press.py` 先单独转向再直进，近距离逐轴修正站位，根据局部速度提前减速，停稳后在近距站位用腕端缓慢推进。保持腿腰步态闭环，抑制上肢独立控制对行走策略输入的扰动。确认连续绿色观测后撤臂。
- `wrist.py` 使用公开本体 MJCF 中的腕端碰撞几何和实测躯干 TF 解逆运动学。在首次发送低层命令前构建运动学模型，避免控制环停顿。

公开按钮练习已验证靠近、停稳、有接触的腕端推进、指示灯变绿、撤臂与仿真停止。练习中，低于步态死区的指令无法获得最后一段位移，站位偏远与关节静态误差也曾使按压未获确认。能力目前依赖按钮面可见、局部接近有净空、静止站位可达及指示灯与其它绿色物体可区分。使用者根据任务中途暂停条件选择停留阈值。

公开组合练习已验证连续跟随、目标停留判定、按钮接近、右腕按压与绿灯确认。接近阶段保留停稳时的距离滞回，以免从步行切换到零速时的位移引发反复起步。

近距保留较远处估计的按钮中心高度、横向位置和朝向，沿表面法线更新距离。跟随阶段用机载里程计和 IMU 检测非指令后退，短暂减小腰俯仰偏置并停稳。丢失标识时，在传感器确认前方有净空的条件下向近期最后观测位置重找。后退触发条件经过实测遥测回放核对。

同一入口已在有场地边界的正式仿真完成跟随、按钮按压、持续绿灯确认和停机。验证仅依赖机载 RGB-D、里程计、关节与 IMU 观测及公开停止回执。
