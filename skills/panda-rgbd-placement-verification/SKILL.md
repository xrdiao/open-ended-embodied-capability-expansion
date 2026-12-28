---
name: panda-rgbd-placement-verification
description: 固定 RGB-D 的单件搬移与容纳效果核验：源区清空、目标区新增、可见性与稳定性。仅评价观测证据，不控制机器人；物体身份、遮挡和完整任务效果需要调用方复核。
---

适用于相机固定、视野覆盖抓放两端、物体放置后可见的桌面操作。需要在同一观测停放姿态采集搬移前、退离后、下一帧三个 RGB-D 快照。以公开 TF 将沿光轴深度转到基座坐标，使用当前观测为源与目标指定中心、半径及适合支撑面的高度阈值。工具统计源区降低的像素和目标区抬高的像素，并比较两帧新增点的中位数位置。

先加载工作区 ROS 和 Python 环境。用 `panda-rgbd-vertical-pick-place/panda_public.py` 采集快照，将其所在目录加入 `PYTHONPATH`，再运行 `python skills/panda-rgbd-placement-verification/verify_placement.py --help`。命令返回 JSON。只在两帧都有足够的正反向深度变化，且新增点位置足够稳定时确认。对宽目标、深容器或不同分辨率，按可见投影面积调整像素门槛和区域。起点和终点区域应避免覆盖同一明显变化物。

来源为授权工作区的公开 Panda ROS 2 接口及既有 `panda_public.cloud`。实测与限制见 [VALIDATION.md](VALIDATION.md)。深度只反映可见几何，应结合 RGB 观察确认物体身份、朝向和容器边界。

### 带固定相机时间和盒口范围的核验

`verify_containment.py` 提供逐视角 `verify_containment()`。三个帧须使用相同内参和相机位姿，并带递增源时间。将源区和内缩后的落区写成接受 mount XY 的谓词，传入实测支撑面和允许的目标高度。可用身份谓词从 RGB 或局部几何筛除邻近物体。函数返回两帧的源区可见与清空像素数、目的区最大新增连通区域、重合率和位置漂移。可见性不足时相应字段为 `None`，换另一视角复核。用实际 RGB 区分邻物被意外抓走的情况。
