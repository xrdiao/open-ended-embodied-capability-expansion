---
name: g1-sdk2-rgbd-yellow-follow
description: Use onboard LiDAR, RGB-D and local odometry to find and follow a yellow-marked moving object on the Unitree G1 high-level SDK2 simulator.
---

适用于提供 G1 基础仿真接口的任务。需要 ROS 2 的 /odom、/tf、/clock、/camera/camera_info、同步的 rgb8 与 32FC1 图像，以及 /lidar/points。机器人速度通过本地 SDK2 LocoClient 发送。依赖当前仿真环境提供的 NumPy、SciPy、rclpy、tf2_ros 和 Unitree SDK2 Python。

在已获授权的工作区启动练习或正式仿真，在同一台仿真主机加载工作区公开的环境配置，然后运行控制器。每次运行只启动一个速度控制器。

```bash
source ./env.sh
source ./ros_env.sh
python -u skills/g1-sdk2-rgbd-yellow-follow/follow_yellow.py --seconds 150
```

LiDAR 在时间戳对应的 TF 下投影到局部里程计系。剔除地面和本体近邻之后选取紧凑物体，短时保留稀疏点云中的候选。接近后使用同一时间戳的 RGB-D 帧识别黄色连通域、过滤无效深度并估计标识表面位置。控制器按相对平面距离和方位刷新高层速度。步态在约 0.17 m/s 的持续前进指令下可能停滞，本仿真验证使用 0.26 m/s 的最小接近指令和距离滞回。

默认跟随距离是标识可见表面约 1.16 米。检测到目标移动后，持续观察其近 10 秒的位置变化，并确认机器人已在目标附近保持约 3 秒，再发送零速度。目标识别主要依赖颜色与时序关联。点云候选搜索适用于可见地面与紧凑物体，拥挤场景中的相似黄色物体、长期遮挡或较长的途中停车需要额外的身份或终点观测。

实现依据为授权工作区的公开 G1 仿真接口及 SDK2 的 LocoClient 实现。验证使用公开动态练习模型和一次机载闭环正式运行，见 VALIDATION.md。
