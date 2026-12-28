---
name: anymal-c-ros2-yellow-marker-follow
description: 在 ANYmal C ROS 2 仿真中，用前视 RGB、LiDAR 和局部里程计寻找并跟随黄色移动标识，确认目标停留后安全停车。
---

# ANYmal C ROS 2 黄色标识跟随

适用于提供公开 ANYmal C ROS 2 接口、可从前视 RGB 辨认饱和黄色标识、可用点云直接测距的仿真。依赖 rclpy、标准 ROS 2 消息、NumPy、SciPy 和 Pillow。运行时保持唯一运动控制者。

在授权工作区创建新的证据目录。以下示例使用公开练习环境，终端通过 EXIT trap 关闭仿真。

```bash
(
    set -e
    mkdir evidence/marker-practice
    ./practice_robot.sh start --model robot/follow_practice.xml --seconds 230
    trap './practice_stop.sh' EXIT
    source ./env.sh
    source ./ros_env.sh
    python -B -u skills/anymal-c-ros2-yellow-marker-follow/follow_marker.py         evidence/marker-practice --seconds 120 --hold 12         >evidence/marker-practice/run.log 2>&1
)
```

正式运行改用工作区的 `./start_robot.sh` 和 `./stop_robot.sh`，按路线长度设置墙钟运行上限，按途中停顿的最大预期时长设置 `--hold`。结束后通过工作区状态接口确认仿真已关闭。

- 颜色校验使用 HSV 连通区域和观测连续性。目标脱离视野时停下前进，转动搜索。
- 根据 `CameraInfo` 和公开模型外参，把 LiDAR 回波投影到 RGB 区域，使用位置相近的多个回波估计机身原点到目标表面的水平距离。RGB、点云、里程计按采集时间校验，缺少新鲜观测时依靠零速度和公开控制器失联超时停车。
- 根据方位、距离和前方余量生成高层 `/cmd_vel`。近距离优先调用 `/control/stop`，暂停发布速度，等目标离开近距范围再继续跟随。近距离时持续修正方位会使步态继续活动。
- 用局部里程计和机载测距估计目标位移。仅在观测到目标已经移动、机器人和目标随后保持近距稳定时确认停留。证据包括首帧和最终机载图像、逐段跟随日志及停车结果。
- `/body_height` 在已验证仿真中需要兼容 Best Effort 的订阅 QoS。迁移本体或仿真版本时需要核对外参、QoS 和点云坐标。同色干扰、长期遮挡、必须绕行的障碍和超出设定时长的临时停留需要额外的判别或规划。

方法参考共享技能 `go2-edu-yellow-marker-follow` 的颜色分割、点云投影和近距停留判定，适配依据为当前工作区的公开 `INTERFACE.md`、`robot/anymal_c.xml` 与运行时发布消息。控制使用高层接口，目标估计源自机载传感器。

## 验证结果

- 公开动态练习验证了近距激活、转弯、短暂停留后恢复跟随、站立等待和关闭。最终机载测距约 1.02 米，连续停留确认 12 个仿真秒。
- 正式仿真验证了初始视野外搜索、移动目标跟随、近距停走切换及终点停留。最终机载测距约 1.16 米，连续停留确认 22 个仿真秒。仿真公开停止回执为 `stopped: true`，状态为无活动实例。终点依据公开传感器连续观测判定。
