---
name: anymal-stair-gauge-inspection
description: "用公开 ROS 里程计、关节反馈和 RGB-D，让位置控制的 MuJoCo ANYmal C 在直线阶梯上接近有色标记、停稳并测读可见圆形仪表指针。"
---

# ANYmal C 台阶巡检

适用于公开机器人模型与已有位置控制桥可用、台阶是近似直线的水平踏面、目标标记在俯视 RGB-D 中可见，以及现场提供可对焦表盘相机的仿真。拓扑、标记位置和阶高由本次观测生成。其他四足机器人须另行匹配模型权重、关节顺序、零位、动作单位和控制频率。

## 来源与复用

| 能力 | 来源 | 输入与输出 |
| --- | --- | --- |
| 公共 ROS 客户端和模型 | 本项目 `infrastructure/phase0_driver.py`、`phase0_sensors.py`、Menagerie ANYmal C；RGB-D 捕获逻辑由已有的 `public_robot.py` 通用模块适配 | 具名关节、机器人本体里程计、RGB-D、TF；输出原生关节位置命令、执行与停止回执 |
| 低层地形感知步态 | [IsaacSim_pretrained_models](https://github.com/tatsuya-ogawa/IsaacSim_pretrained_models/tree/0af4c8bfd2d049e67ba99886c5e35d3e926a8248/anymal_c_rough_direct)，ONNX Runtime 1.32.0 CPU（或已验证的 NumPy Gemm/Elu 推理后端） | 235 维观察，包含局部速度、重力、速度指令、关节偏差及速度、187 维高度和上一动作；输出 12 维关节位置目标 |
| 台阶测绘与调度 | `terrain.py`、`policy_adapter.py`、`inspect_route.py` | RGB-D 加相机标定拟合踏面和标记；由里程计生成平面速度/偏航指令，通过动作限速和软件阻尼适配原生位置伺服 |
| 表盘测读 | `gauge.py` | 表盘 RGB-D 图像；校正斜视投影后输出表针相对 12 点方向顺时针角、可见刻线角、像素证据。有公开标定时才换算物理单位 |

权重与环境参数固定于 `0af4c8bfd2d049e67ba99886c5e35d3e926a8248`。资产目录含原始 ONNX、外置张量、配置、版本及许可证。当前核验的关节顺序依次是 HAA、HFE、KFE，每组为 LF、LH、RF、RH。高度扫描前后范围 1.6 m、左右 1.0 m、间距 0.1 m，来自公开 RGB-D 拟合的地形。Isaac Lab Direct 模型将高度向量放在上一动作之前，和常见 Manager-Based 顺序不同。

## 调用

从已授权的项目工作区加载 `./env.sh`。由主控选空闲 ROS domain 启动一个带公共话题的仿真实例。ANYmal C 桥接采用 `--robot anybotics_anymal_c --public-only`，`/base/odometry` 的 twist 在 `base` 坐标系。使用原生位置控制和默认 50 Hz 控制周期。ONNX Runtime 如未安装，可在新工作区安装 `onnxruntime==1.32.0` 后将该依赖目录加入 `PYTHONPATH`。如果该包缺失，`policy_adapter.py` 会自动使用同目录 `numpy_onnx.py`，读取原始 ONNX 图及外置张量，不改变网络权重、输入输出或动作映射。该后端仅支持目前验证的静态 float32 Gemm/Elu 图，不是通用 ONNX Runtime。

```bash
skill="$PWD/skills/anymal-stair-gauge-inspection"
export ROBOT_EVIDENCE_DIR="$PWD/evidence"
mkdir -p "$ROBOT_EVIDENCE_DIR"
python "$skill/scripts/public_quadruped.py" survey scene_overview
python "$skill/scripts/inspect_route.py" <新执行名> \
  --model "$skill/policy/policy.onnx" \
  --terrain "$ROBOT_EVIDENCE_DIR/survey_scene_overview.npz" \
  --overview-camera scene_overview --gauge-camera scene_gauge_close \
  --speed .34 --servo-damping .019 --reverse
```

相机名由本次公开接口确定。读表前确认视线在停靠姿态下保持通畅。`--stop-short` 可在保持最终标记验证边界的前提下留出观测空间。按初始朝向和着陆空间决定 `--reverse`。启动后日志包含踏面观测、逐级通过、最终静止窗口与两帧表针估计。首次运行或新机器人接口可用 `--check-stand` 单独检查站姿。遇到低速步态死区时先检查定位和着陆范围，然后基于公开反馈调整近标记速度与停靠滞回。保持平衡策略运行到读表结束，再调用公开停止服务并结束该仿真。早期直接切换静态 IK 未通过初始试验；后续 Station B 通过基于公开足端几何的条件式站立交接，见下节。

## 可组合能力：地形运动与站立交接

- `Policy(graph, terrain)` 可以独立用于基于速度指令的闭环运动，`terrain` 只需实现 `height(xy)` 接口。现有 `Terrain` 和 `Mission` 面向直线、连续上升的踏面；不保证复杂拓扑或绕障路径有效。新的路径、地形模型和阶段应由本次公开观测生成。
- `stance_hold.py` 提供 `Support(public_model, terrain)`（当前模型为 Menagerie ANYmal C，terrain 提供 goal 和 height）、`level_feet(support, state)` 和 `StandHandoff(policy, support, robot, event)`。输入为当前公开本体状态、足端运动学及地形；输出为由上一关节目标与足端高度修正计算的关节目标。先检查四足几何间隙、质心投影、位置、倾斜和速度，满足条件才交接；速度指令恢复或姿态不稳时返回原运动策略。调用者须维护 `robot.last_position` 为实际最近发出的关节目标，并保持限幅、控制时间戳和安全停止。默认阈值为 Station B 已测试参数，适用性须根据新观测核实。
- 此交接只估计几何支撑，不等价于测得足底接触力；不提供场景路线、历史轨迹或评价信息。站立期间应持续控制与反馈采集，包括读表过程中，不能只凭到达位置判定稳定。
- 两个模块来自 Station B 的实际执行，原始记录保持不变。NumPy 后端已通过输入变化预检和闭环执行，尚未做与 ONNX Runtime 的完整数值一致性测试；站立交接在同一本体与水平平台上验证过，不保证所有地形成功。

## 证据

`ROBOT_EVIDENCE_DIR` 中保存 RGB-D 快照、命令和事件记录。需核对机体依次跨过观测到的踏面，持续停在标记内且速度收敛，两张新表盘图的读数一致。独立评价是否执行需单独记录。

读数需要由可见标定刻度换算时，可调用 [指针表盘测读](../analog-gauge-reading/SKILL.md) 进行独立像素复核。已有 RGB-D 读表器继续负责表盘几何和斜视校正。
