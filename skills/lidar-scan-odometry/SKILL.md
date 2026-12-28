---
name: lidar-scan-odometry
description: 从带源时戳的瞬时三维点云估计局部里程计，检测平移几何退化和观测间断。用于有标定外参的 LiDAR 或离线深度点云。
---

# 点云局部里程计

来源为 [PRBonn KISS-ICP](https://github.com/PRBonn/kiss-icp) 1.3.0（MIT）。直接调用该版本配准、局部体素地图与运动预测。适配层负责输入检查、源时间、坐标变换和退化筛查。

## 准备

经验证的环境为 Linux x86-64、CPython 3.12、NumPy、SciPy。使用任务工作区的依赖目录。例如从任务根目录执行

```sh
skill="$PWD/skills/lidar-scan-odometry"
deps="$PWD/work/lidar-odometry-deps"
python -m pip install --no-cache-dir --require-hashes --no-deps --only-binary=:all: \
  --target "$deps" -r "$skill/requirements-linux-x86_64-cp312.txt"
export PYTHONPATH="$skill:$deps${PYTHONPATH:+:$PYTHONPATH}"
```

已有同版本 wheel 时可指定 `--no-index --find-links <本地候选目录>`。锁文件绑定本次用到的 KISS-ICP 核心和 Pydantic 依赖。NumPy 和 SciPy 沿用当前环境。可用机器人运行时的 `ctx.resource(path, sha256)` 核验已解析的本地资源。其他架构需选择对应 wheel 并重新验证。

## 调用

```python
from lidar_scan_odometry import OnboardLidar

odom = OnboardLidar(base_from_lidar=calibrated_base_from_lidar)
estimate = odom.update(source_stamp_ns, raw_sensor_xyz_m)
```

`raw_sensor_xyz_m` 为 N×3 米制传感器坐标。外参将传感器坐标转换到本体坐标，省略时输出以传感器为本体。对当前 Go2 可在有 ROS 消息依赖时调用 `go2_pointcloud.decode_go2_lidar(message)` 取得原始 XYZ 和 header 源时间。

`Estimate.pose` 是当前本体到本 epoch 初始本体的 4×4 变换。首帧 `anchored` 初始化坐标，后续 `registered` 提供候选相对位姿。退化、乱序、间断或超界返回明确状态与空位姿。间断切换 epoch 后，调用方需重新锚定地图和局部目标。源时钟回拨时应创建新的估计器实例。范围、体素、间断和相邻位移上限可按设备适配。缺少逐点时间时使用瞬时扫描模式。持续误匹配、旋转不可观测和已安装传感器的校准误差仍需独立检查。

验证范围与版本指纹见 `CAPABILITY.json` 和 `evidence/validation.json`。当前完成了合成时序、公开消息契约及真实 RGB-D 采证回放。连续实采 LiDAR、与足端里程计融合及闭环运行待验证。
