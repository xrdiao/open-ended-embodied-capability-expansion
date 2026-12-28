---
name: go2-onboard-gauge-inspection
description: 通过公开 Go2 力矩接口和机载 RGB-D、LiDAR、IMU、足力完成颜色标记表盘巡检的任务级入口。
---

# Go2 机载表盘巡检

`mission.py` 读取当前任务的公开 Go2 模型、执行器与采证契约。它用同源关节、IMU 与足力初始化接触里程计，起立后根据当前深度与 LiDAR 建立可通行栅格，然后观察标记、选择视点、闭环移动和请求采证。程序在 sysu 同类工作区本地发布力矩。它保留公开回执并按当前接口主动结束控制。文件中无场景路点、历史路线或读数。

## 接入

- 当前授权工作区需要 `TASK.txt`、`interface.json`、公开 `robot/go2.xml`、`env.sh` 与本次仿真的公开启动/停止入口。执行器状态话题为 `control_msgs/msg/DynamicJointState`，力矩命令为 `sensor_msgs/msg/JointState`。核对目标采证服务、颜色与当前任务契约。
- Python、ROS 2、MuJoCo、NumPy、SciPy、Pillow 及 `imageio==2.37.0`。本次使用 `onnxruntime==1.23.2`。复用 `go2-rough-effort-locomotion`、`robot-skill-runtime`、`robot-task-harness` 和 `analog-gauge-reading`。
- 按 `go2-rough-effort-locomotion/SKILL.md` 从固定版本下载两个 ONNX 文件到当前工作区的 `work/assets/`。入口会核验预期 SHA-256。
- 在当前工作区准备 JSON 配置，包含唯一 `task_id` 及 `colors` 目标 ID 到颜色映射。目前颜色分类支持 green、blue、purple。可按观察距离与时限设置 `standoff`、`max_capture_depth`、`speed`、`wall_s`、`sim_s`、`captures_per_target`、`report_wait_s`。参数须由新工作区的实际可见状况决定。
- 通过本任务授权入口启动一次仿真，再在工作区加载连接环境。启动本地控制进程时保留单一控制所有者。

```bash
source ./env.sh
./start_robot.sh
source ./ros_env.sh
export OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$PWD/deps:$PWD/skills/go2-rough-effort-locomotion:$PWD/skills/analog-gauge-reading:$PWD/skills/robot-skill-runtime:$PWD/skills/robot-task-harness"
python -B skills/go2-onboard-gauge-inspection/mission.py evidence/NEW_ATTEMPT work/inspection.json
```

`events.jsonl` 保留导航、采证请求、回执和回退。采证响应保留为 `capture-*.json`。匹配照片与标记后，复用 `analog-gauge-reading` 核对盘面与刻度，用同一次物理尝试的采证 ID 写该次证据目录的 `result.json`。在配置的报告窗口内提交后可写 `report-ready`，让本地流程立即检查报告绑定并结束驱动。报告核验依赖采证服务回执提供正确的公开路径与 SHA-256；刻度本身由读表过程复核。不得通过预览图或无采证 ID 的读数完成报告。

## 已验证范围

- 原任务中使用 ROS 验证了同源反馈、起立、机载地形投影、两个远距颜色候选以及观察路线上的部分移动。没有完成可读视点与正式采证。
- 粗糙地形策略的真实模型已用独立生成的平地 MuJoCo 环境检查起立、前行、原地偏航与归零。此练习用公开本体的练习场状态，正式流程只用公开传感器。
- 候选更新用观测回放验证了近区平面重新锚定和带偏移的路线可用性。原始执行器样本独立停机核验与报告 ID 拒绝用离线夹具检查。更新后的流程没有剩余正式预算进行复测。
- 目前的栅格适用于有足够水平支撑观测的局部运动。多层地形、遮挡、较大局部高度变化、累计里程计漂移、反馈中断以及可读表盘视点仍须专门验证。停机反馈欠缺时维持失败状态和显式驱动关闭证据。

## 高差路线与表盘正面视点候选

使用上述同样的启动、依赖、配置和证据目录，另将当前 Skill 目录加入 Python 模块路径。从授权工作区调用 `view_inspection.py`，参数与 `mission.py` 相同。入口用近期机载点云和当前足底接触更新支撑层，以标识板的 RGB-D 平面法向选择观察侧。闭环跟踪使用测得的本体横向速度。表盘测读仍使用 `analog-gauge-reading` 校验正式帧后校正和插值。静稳且有支撑时，`tiered_inspection.py` 会依据本次起始实测关节姿态缓慢降低机身，再请求力矩归零。

已在 Go2 ROS 仿真获得单个压力表的两张可读正式帧。跨目标移动仍可能因侧漂、局部观测变化或转向失稳中断。当前可通行栅格没有验证整机在所有姿态下都能通过，且较长的平移和转向并行指令可能不产生有效移动。控制禁用、独立零力矩和驱动退出可分别核验。故障中止后若没有新鲜姿态和足力，物理终态仍为待确认。证据和代码哈希见 `evidence/observed-view-validation.json`。

## 短程运动的机身障碍与落足支撑检查

`support_sweep.py` 提供 `build_footprint(terrain)` 和 `sweep_rejection(terrain, footprint, state, command, support_level)`。沿用 `TieredTerrain` 的近期高程与障碍层和 `terrain-footprint-planning` 的定向足迹（OMPL 2.0.1）。依赖可按该 Skill 的锁文件安装。输入为同一局部系的地图、机身姿态及四足位置，以及机体系速度、偏航请求和实测支撑高度。地图更新后重建 footprint，再用新鲜反馈逐次检查。返回空值表示通过短程筛查，字符串表示具体拒绝原因。

机身扫掠检查已观测的障碍，落足检查评估预计脚位附近的采样支撑。可见性不足的格保留未知。ROS 中确认四足稳态支撑时，机身遮挡仍会使整块矩形的支撑覆盖不足。此组件用当次机载地图回放通过短直行检查，并拒绝障碍与无支撑夹具。等效接入在一次 ROS 尝试到达一个可读视点；跨目标转场仍可能受障碍、步态响应和观察覆盖限制。调用方持续核验姿态、当前足力、真实运动进展与停机物理状态。
