---
name: g1-fixed-wrist-tabletop-push
description: 用固定手 Unitree G1 的低层 SDK2 和机载 RGB-D，在同一桌面上推移可辨色方块并核验落区。
---

# G1 固定手桌面推移

适用于普通 G1 29 DoF 的公开仿真接口。桌面近似水平，红色方块与蓝色区域可由头部相机区分，初始朝向面对桌边，站位和推移路线有净空。台面、方块与目标从当前 RGB-D 计算。移动方式为手腕接触推移。近距离逼近深度下限时，用初始帧的方块与蓝区相对位置校正当前定位。

步态和平衡复用授权快照的 `g1-decoupled-position-balance`。使用 GR00T 的固定版本权重和公开配置。关节指令经 `g1-sdk2-onnx-rgbd-lidar-tracking/lowlevel.py` 发布。手臂用公开 MJCF 做腕部逆运动学、桌面间隙和自碰撞检查。关节空间进场路径受检，推移后沿原路径撤回。撤回后采集四张独立源时间的 RGB-D 帧，记录方块中心离各边的余量、桌面高度及双足力。

## 运行

调用方负责用工作区约定的脚本启动和停止仿真。激活已授权工作区的 Python 环境，再检查 GR00T 权重。

```bash
source ./env.sh
python skills/g1-decoupled-position-balance/prepare_resources.py --resources artifact-cache/gr00t
source ./ros_env.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -u \
    skills/g1-fixed-wrist-tabletop-push/tabletop.py run-label --push
```

每次使用新标签。程序将初始、近台、接触和收手后的机载观测存入 `evidence/<run-label>/`。结果文件的 `visual_success` 报告机载视觉检查。程序依赖 NumPy、SciPy、MuJoCo、Pillow、PyYAML、ONNX Runtime、rclpy 及公开 SDK2。本体局部位姿来自公开里程计与 IMU。

检查台边几何、方块尺寸与目标余量后再复用。台下障碍、狭窄桌面、堆叠、遮挡、近距深度缺失和里程计漂移可能使规划或核验失败。跨桌面运输和实机尚未验证。

步态来源为 [NVlabs GR00T WholeBodyControl 固定版本](https://github.com/NVlabs/GR00T-WholeBodyControl/tree/1e1ec4f5f27e6c3e03048f693bd7c60cce04afda)。具体权重、许可、校验和由授权快照的 `prepare_resources.py` 定义。模型和关节命名来自工作区 `robot/`。

## 较远桌面和画面裁切

初始镜头低于桌面视线、起始朝向指向可通行的直线路段时，在推移命令上加 `--survey-approach --verify-backoff`。程序抬高视线扫描桌面，使用 LiDAR 检查前进走廊，沿已走过的路短距离后退以获取验证帧。障碍触发停止，需要其他具备绕障能力的调用方选择新站位。

固定视野仍裁去方块顶面时，可从退后采集的 RGB-D 复核。两个可见垂直侧面确定方块角和方向，高度给出边长。跨帧对齐蓝区可见边界后，计算所有重建角点到目标边界的余量。该步骤适用于方块平放、相机面对近似对齐的矩形蓝区，且至少一帧能看到更完整的远边。源时间一致性和完整轮廓检查保留在原始运行结果中。

```bash
python skills/g1-fixed-wrist-tabletop-push/verify_cube.py evidence/run-label
```
