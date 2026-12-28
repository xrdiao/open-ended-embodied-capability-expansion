---
name: g1-sdk2-onnx-rgbd-lidar-tracking
description: 使用公开 SDK2 LowState/LowCmd 接入 G1 29 DoF 速度步态，并以本地 ROS 2 RGB-D、LiDAR、TF 跟踪黄色实体标识。
---

# Unitree G1 29 DoF 低层跟随

适用于开放 G1 29 DoF PR 模式和独立 ROS 2 机载观测的仿真。场地应为可步行平地。要求目标具有高饱和度黄色表面，LiDAR 可以观察到地面和目标附近的障碍物。走路、转向和停车由同一个 50 Hz 步态模型连续执行。

## 组成

- lowlevel.py 将公开本体的关节限位、陀螺仪和 wxyz 四元数映射到速度策略。按 LowState 毫秒 tick 以 50 Hz 更新策略，并对可用的最新 tick 发布 SDK2 CRC 校验的 29 路 LowCmd。其余六路保持关闭。
- perception.py 按机载时间戳对齐 RGB、光轴深度以及 TF，把黄色连通域反投影到局部里程计。LiDAR 去除地面后，提取附近净空和可供接近检查的小物体。颜色仍未确认时，小物体仅用于引导接近。
- follow.py 在本地将目标方位和距离转为步态速度。目标暂时出画时，优先关联附近 LiDAR 观测。终点判定要求近期黄色观测、曾发生足够移动、机器人保持近距和目标持续停留。执行日志、首帧和终点图保存在调用工作区的 evidence/。

## 调用

从获授权的工作区启动其仿真接口，然后加载环境。需要 Python、SDK2、rclpy、传感器和 TF 消息、NumPy、SciPy、PyYAML、ONNX Runtime、Pillow。示例使用 workspace 公开的 robot/g1_29dof.xml、skills/、evidence/ 和生成的 ros_env.sh。

```bash
source ./env.sh
source ./ros_env.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -u \
  skills/g1-sdk2-onnx-rgbd-lidar-tracking/follow.py \
  --name marker_follow --seconds 170 --wall-seconds 480
```

由调用方在进程退出后执行对应的 stop 脚本并核实状态。工作区提供的 stop 命令应由同一个监督脚本在正常和异常退出时调用。终点是从公开观测推断的停留位置。长于停留阈值的中途停顿可能产生同样的观测，应按任务调整 --stop-hold。仅有局部绕障，复杂遮挡、多黄色物体、狭窄通道、起伏地面和真实机器人均需另行验证。

## 来源与验证

步态由已有 g1-position-velocity-locomotion 技能提供，其配置和 ONNX 权重来自 [Unitree RL Lab G1 29 DoF velocity v0](https://github.com/unitreerobotics/unitree_rl_lab/tree/4960b84732b0c2ec593dccbfe963fda1bcd7b1e3/deploy/robots/g1_29dof/config/policy/velocity/v0)。策略 SHA-256 为 610c27e463a8f666aa50a06346678c00b4df3859f10b54bcc1f817c28251406f。配置 SHA-256 为 64b04c0596a7010f39f8ac6e9ec46dc750141063cdcf2d42c83ecc444e57bc63。SDK2 消息、关节顺序与传感器外参来自调用工作区的公开接口、本体文件和运行时 TF。

公开动态练习场已验证从 LiDAR 接近、RGB-D 确认、跟随转弯与中途停顿，到累计 13 个仿真秒停留判定与停止。练习日志末次黄色观测距离约 1.60 米，375 个黄色观测，实际停止回执确认。代码中的 PNG 保存另经正式运行首帧验证。


有场地边界的正式仿真进一步验证了低层接管、从机载 LiDAR 搜索过渡到黄色锁定、连续转弯跟随和停机。一次运行获得 757 帧 RGB-D 黄色观测，局部里程计累计约 10.06 米。末帧估计跟随距离约 1.61 米，终点图可见目标停在绿色圆形区域，停止回执有效。验证依据为公开传感器日志、相机画面和接口停止状态。
