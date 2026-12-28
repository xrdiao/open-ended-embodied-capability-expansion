---
name: terrain-footprint-planning
description: 在已观测高程栅格上用 OMPL 规划平面位姿路线，检查定向足迹、局部高差和沿路径扫掠。可独立用于观察视点接近或局部绕行。
---

# 高程栅格足迹规划

来源为 [OMPL](https://ompl.kavrakilab.org/) 2.0.1（BSD-3-Clause）。使用其 SE(2) 状态空间、RRTConnect 与离散运动检查。适配层提供定向足迹和路线核验所需的几何判据。

## 准备

经验证的环境为 Linux x86-64、CPython 3.12 和 NumPy。从任务根目录执行

```sh
skill="$PWD/skills/terrain-footprint-planning"
deps="$PWD/work/terrain-planning-deps"
python -m pip install --no-cache-dir --require-hashes --no-deps --only-binary=:all: \
  --target "$deps" -r "$skill/requirements-linux-x86_64-cp312.txt"
export PYTHONPATH="$skill:$deps${PYTHONPATH:+:$PYTHONPATH}"
```

已有 wheel 可以加 `--no-index --find-links <本地候选目录>`。依赖和结果留在任务工作区。

## 调用

```python
from terrain_footprint_planning import SupportGrid, ompl_route

grid = SupportGrid.from_fastdem(current_grid_csv)
footprint = grid.footprint(half_x=body_half_length, half_y=body_half_width,
                           max_span=validated_local_height_span)
proposal = ompl_route(footprint, current_se2, goal_se2, seconds=planning_budget)
```

也可直接提供 `SupportGrid(x, y, height, obstacle)`，坐标轴为升序、同间距的格中心，`height` 和布尔 `obstacle` 形状为 len(x)×len(y)，未知格使用 NaN。起点、终点和地图使用同一局部系，SE(2) 为米与弧度。默认矩形和高差仅是当前 Go2 离线筛查的初值，接入时根据本体包络、支撑和定位误差设置。

返回 `exact` 表示找到精确终点的几何路径且通过独立的离散扫掠检查。`invalid_start`、`invalid_goal`、`no_exact_path`、`independent_sweep_rejected` 均不提供可执行路径。限时未找到路线不证明不可达。调用方负责保持地图与位姿的新鲜度，在动作前和执行中用当前观测复核。

可与 `observed-elevation-mapping`、`lidar-scan-odometry` 组合，也可只替换其他规划器的局部几何查询。运行时组合沿用 `RobotContext`，规划调用可注册为 `motion=False`。动力学、足端落点、侧滑和路径跟踪仍需在控制能力中验证。
