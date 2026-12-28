---
name: go2-ground-region-reading
description: 从源时间配对的机载 RGB-D 提取地面数字圆区、保留可见字符证据并生成俯视读数图像。
---

# 地面彩色区域观察

`floor_regions.py` 接受同步 RGB8、米制 optical-Z 深度、相机针孔内参、相机到本体外参和采样时刻本体到局部系位姿。元组结构与 `go2-onboard-gauge-inspection/observe.py` 的 `frame()` 一致。输入颜色来自当前任务，支撑高程来自当前机载反馈。返回每个候选的时戳、像素框、局部三维位置、色域、白色字符像素和可读候选标志。

`frontoparallel_crop(sample, detection)` 根据该帧的地面几何生成俯视 RGB8 图。保留原 RGB-D、标定、时戳与视点，交叉核对多帧后读取图中数字。候选标志只说明采样完整度与可见白色字符，数值由调用方核验。低分辨率、反光、遮挡、颜色范围改变、地面倾斜、配准或支撑高程失准时，增补视点并重新检查。

```python
from floor_regions import detect_ground_regions, frontoparallel_crop

candidates = detect_ground_regions(sample, requested_colors, measured_support_height)
for key, candidate in candidates.items():
    if candidate["readable"]:
        image = frontoparallel_crop(sample, candidate)
        save_for_reading(key, candidate["stamp_ns"], image)
```

依赖 Python 3.10+、NumPy、SciPy、Pillow。颜色范围目前支持 green、blue、purple。来源为公开 RGB-D 针孔反投影、色彩连通域和平面重采样。

地面区域入区与停稳可组合 `go2-floor-region-navigation`。读数可见条件与入区条件分别核验。

独立练习与正式 Go2 ROS 中的组件验证见 `CAPABILITY.json` 和 `evidence/validation.json`。有色地面区域的可读图像已通过真实机载回放。长程搜索、三色全覆盖与失稳后的机身恢复仍需要闭环证据。

## 统一能力入口（候选）

`ctx.call("go2-ground-region-reading", goal, base_pose=base_pose, colors=colors, support_height_m=height_m)`。

- `goal` 是源时间配对的 RGB-D `ObservationFrame`，包含 RGB8、米制 optical-Z、针孔内参和 `base_from_sensor`。
- `base_pose` 是同一 epoch 下的 `PoseEstimate`，把 `base_link` 转到观测局部系。相机和位姿源时戳相差最多 35 ms。`support_height_m` 使用同一局部系的机载支撑高程。
- `colors` 可从 green、blue、purple 选取，需要去重。返回局部系、源时戳、`detections` 和候选的 `rectified_png`（按颜色索引的 Base64 PNG）。
- `effective` 表示至少返回一张达到图像筛选条件的俯视图。调用方从图中复核数字。`degraded` 表示本帧没有满足条件的图像，仍返回检出的几何信息。

入口仅执行感知，适用于离线回放和获准练习。独立练习验收前保持 candidate。
