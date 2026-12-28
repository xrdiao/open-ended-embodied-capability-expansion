---
name: g1-rgbd-yellow-marker-follow
description: 通过公开 SDK2 低层关节接口控制 G1 29 DoF 仿真，使用机载 ROS 2 RGB-D 搜索并跟随黄色移动标识，在目标持续停留后关闭仿真。
---

# G1 29 DoF 黄色标识跟随

适用于具备 `rt/lowstate`、`rt/lowcmd`、头部 RGB-D、`/odom` 和 `/tf` 的原始关节控制仿真。仿真负责动力学，程序通过 UDP 本机回环上的 SDK2 发布关节 PD 设定值。运行时使用单一控制者。

## 使用

把本目录放在授权工作区的 `skills/` 或 `skills/` 下，工作区需提供公开启动、停止、环境和机器人模型文件。依赖 NumPy、SciPy、Pillow、PyYAML、ONNX Runtime、ROS 2 Python 客户端、TF2 和工作区 SDK2。离线检查另需 MuJoCo。

以工作区根目录为当前目录，检查或获取固定版本策略。每次闭环运行使用新证据目录。

```bash
skill=skills/g1-rgbd-yellow-marker-follow
bash "$skill/fetch_policy.sh"
bash "$skill/run_g1.sh" practice evidence/marker-practice --seconds 105 --hold 12 --distance 1.29
bash "$skill/run_g1.sh" formal evidence/marker-formal --seconds 225 --hold 22 --distance 1.29
```

运行器通过公开脚本分配本机 SDK2 和 ROS 域，控制器退出后关闭仿真并记录状态。练习默认加载公开动态练习模型，可通过 `G1_PRACTICE_MODEL` 指定工作区内的另一个公开练习模型。 `--seconds` 和 `--hold` 使用仿真时间。停留阈值应大于任务允许的途中暂停时间。

## 实现

- `walker.py` 每 20 个仿真毫秒对 Unitree RL Lab 速度策略推理。特征使用五帧历史，依照配置映射关节顺序、位置偏移、动作尺度和 PD 增益。腰部俯仰偏置扩大头部相机的前方视野。关节位置观测减去该偏置，使策略能在实测仿真中保持平衡。
- `vision.py` 按 ROS 时间戳同步 RGB 和深度，使用连通黄色像素、有效深度和上一帧位置选取标识。以相机内参和同时间 TF 将距离、方位和深度走廊转换到局部里程计坐标系。
- `follow.py` 管理转向搜索、接近、跟随和停留确认。跟随使用速度下限与近距滞回，适配小速度指令死区。只有观测到目标发生位移，且随后机器人与目标在近距持续稳定，才报告 `terminal_hold`。姿态异常、低层状态丢失和超时都返回独立退出原因。
- `track.jsonl` 记录机载位置、距离、速度命令和停留时长。 `acquired.png`、`terminal.png`、`result.json`、`stop.json`、`status-after.json` 提供首帧、终态及停机证据。距离是机器人至标识表面的水平距离。

## 来源和验证

- 步态权重、部署配置和观测定义来自 [Unitree RL Lab 固定版本](https://github.com/unitreerobotics/unitree_rl_lab/tree/4960b84732b0c2ec593dccbfe963fda1bcd7b1e3/deploy/robots/g1_29dof)。`fetch_policy.sh` 固定下载路径并校验两个制品的 SHA-256。
- 感知和终点判定参考授权库中的 `go2-edu-yellow-marker-follow` 与 `anymal-c-ros2-yellow-marker-follow`。G1 的坐标、相机深度和低层命令以公开 `INTERFACE.md`、机器人描述和运行时观测为准。
- 已在公开 MuJoCo 模型上验证从站立进入步态、转向和回到站立。在公开动态练习的旋转变体中，通过转向搜索捕获初始视野外的标识，跟随转弯及途中停顿，最终在约 1.52 米处连续观察 12 个仿真秒并关闭仿真。
- 正式闭环验证覆盖初始视野外搜索、跟随移动目标和近距持续观测。目标停止后，机器人在约 1.51 米处持续观察 22 个仿真秒。公开停机回执确认仿真已关闭。终点由机载观测判定。
- 深度走廊用于近障反应。长时间遮挡、多个相似黄色物体以及需要全局绕行的布局仍需要更强的目标关联和路径规划。腰部俯仰和转向速度应在迁移到其他模型前重新验证。

