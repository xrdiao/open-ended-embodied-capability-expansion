---
name: g1-decoupled-position-balance
description: 将 NVIDIA GR00T 的 G1 腿腰 Balance/Walk ONNX 控制器接入公开 50 Hz 具名位置桥接，保留双臂及手指的独立目标。
---

# G1 解耦腿腰平衡与速度命令

固定上游版本为 `NVlabs/GR00T-WholeBodyControl@1e1ec4f5f27e6c3e03048f693bd7c60cce04afda`。两个模型和配置均校验 SHA-256。模型许可证随上游资源提供。每个任务通过已授权的内容寻址制品库按 SHA-256 复用或获取资源，缺少工作区副本时运行本目录的 `prepare_resources.py --resources <工作区内目录>`。复用 `g1-position-velocity-locomotion` 的公共 ONNX Runtime 装载及 canonical joint order。Python 依赖为 NumPy、PyYAML 和公共步态 Skill 的 ONNX Runtime。

```python
from g1_gr00t_position import DecoupledPosition
policy = DecoupledPosition(session.actuators, resources)
target = policy.command(state, body_velocity, upper_target, measured_start,
                        startup_blend, height=height_command_m)
session.publish(state, target)
```

上游 516 维输入由连续六帧公开观测组成，输出 15 路腿腰目标。适配保留 29 路上游本体顺序，从具名 29 或 43 路接口取反馈，并在力限幅内把上游 PD 力矩换算为原生位置目标。上肢目标使用同一执行器顺序。调用方保持单一控制所有者，处理启动前的双足支撑、当前高度和躯干姿态、目标插值、净空、时间跳变、失联、倾角、持物反馈和安全停机。默认高度仅是接口默认值，接管时应基于当前状态逐步过渡。

本轮用带手 G1 完成多次空载转向、接近工作台和低姿站立，并记录 ROS 接入、姿态和停机。曾在屈膝后按站立高度重新接管时触发倾角保护，故调用方应在实测双足安静支撑下衔接原高度。验证样例和上层行为位于本次 task_003 的 evidence/，公共入口无场景目标或路点。平衡控制器本身不提供持物成功判定或碰撞保证，带载闭环按实际测试重新验证。

- 上游发布页和模型许可证见 [GR00T-WholeBodyControl](https://github.com/NVlabs/GR00T-WholeBodyControl/tree/1e1ec4f5f27e6c3e03048f693bd7c60cce04afda).
