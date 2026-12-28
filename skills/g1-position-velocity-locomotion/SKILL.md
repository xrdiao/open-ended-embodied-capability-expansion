---
name: g1-position-velocity-locomotion
description: 从公开机载观测得到的局部 XY 目标和净空栅格出发，执行 Unitree G1 空载平地导航。也可单独调用 29 路速度步态、局部绕障规划和绿色地面区域检测。
---

# Unitree G1 空载局部导航

使用项目公开的 50 Hz 原生位置桥接、公开 G1 MJCF 和 interface.json。支持 29 路身体与 43 路带手接口，依据执行器名称适配顺序。开启控制前要求双足安静支撑和接近站姿。步态接管身体29关节，手指保持启动时的观测位置，命令遵循各关节限幅。使用前确认空载且整机在候选路径内有足够的净空。适用范围是已观测平坦地面，避免用于持物、行走时覆盖腰臂关节、台阶和未观测区域。

## 准备与调用

在本体工作区激活其公开 Python 环境。Python 3.10+ 需 NumPy、SciPy、PyYAML、MuJoCo、rclpy 和桥接消息。运行 `python skills/g1-position-velocity-locomotion/prepare.py --install-runtime`，校验随 Skill 保存的步态权重和配置，并按需准备 ONNX Runtime 1.23.2。环境已有可导入的 ONNX Runtime 时直接复用，否则安装在该 Skill 的本地缓存。无安装需求时省略该选项。将该 Skill 目录加入 Python 模块搜索路径。ROS 入口会使用同一公共 Skill 库的 `go2-rough-effort-locomotion/contact_odometry.py`。

在已经授权并启动的机器人连接上，调用方初始化 rclpy，构造公开模型与接口节点。感知可通过同一节点订阅，或由调用者已有的感知组件提供。

```python
from g1_ros import G1Ros
from locomotion import PositionGait, navigate
from observed_grid import observed_grid

io = G1Ros(public_model_path, interface_metadata)
try:
    gait = PositionGait(io.actuators, io.stand)

    def observe(state):
        raster = latest_public_raster(state.stamp_ns)
        if raster is None:
            return None
        return observed_grid(raster.stamp_ns, raster.free_xy, raster.origin_xy, raster.cell_m)

    result = navigate(io, gait, observe, observed_goal_xy, clearance_m=body_envelope_m)
finally:
    io.destroy_node()
```

`latest_public_raster` 由已有感知提供，使用和 `io.odom` 一致的会话局部坐标（米），以采样源时间标记。角度为弧度，二维栅格轴序为 `[x, y]`，原点为第一个单元中心。True 表示已有观测确认平地和身体高度范围内的净空，遮挡、边界外和未观测格均按不通行处理。回调只读取已有数据，避免阻塞 50 Hz 循环。整机包络半径由调用方按本体和所允许的动作提供，包含摆臂、转向及制动余量。已有地图实现也可直接提供 `FreeSpace(stamp_ns, obstacle_xy, swept_clear)`；无当前数据返回 None。改变局部目标时不需要改步态、规划或 ROS 代码。

`navigate` 根据近距路径持续生成步态指令，检查时效、双足支撑、姿态和扫掠净空。返回 `reached`、`blocked`、`retryable_failure`、`safety_abort` 或 `stop_unconfirmed` 及具体原因。先处理反馈或净空障碍，再用新观测重试。时钟或里程计 epoch 失效后，重新建立会话并重新表达目标。停机检查基于新的 `enabled=false` 反馈和 `DynamicJointState` 的具名实测及锁定位置；该回执仅证明控制停用与位置锁定。驱动进程和物理稳定性由任务方另行确认。发生失稳时，原生 stop latch 仍可能无法防止跌倒。

## 可组合入口与验证边界

- `PositionGait.command` 接收同步状态、局部身体速度指令和混合系数，生成符合同一执行器顺序的目标。原 `VelocityGait.command` 仍接受 Unitree 标准顺序的 29 路向量。
- `LocalPlanner.plan(start, goal, obstacle_xy)` 使用局部二维点生成 A* 路径。直接调用须另行验证扫掠净空；`green_observations(...)` 可独立从 RGB-D 检测绿色地面区。
- 步态权重与配置来自 [Unitree RL Lab G1 29-DoF velocity v0](https://github.com/unitreerobotics/unitree_rl_lab/tree/4960b84732b0c2ec593dccbfe963fda1bcd7b1e3/deploy/robots/g1_29dof/config/policy/velocity/v0)，校验值见 prepare.py。原低层步态曾在项目 G1 平地仿真任务执行。新目标级入口的验证范围为公开模型运动学、真实 ONNX 推理、回放式反馈和真实 ROS 消息类。新闭环组合仍需独立物理验证。
