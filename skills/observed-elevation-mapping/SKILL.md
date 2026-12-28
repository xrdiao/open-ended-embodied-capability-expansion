---
name: observed-elevation-mapping
description: 使用 FastDEM 将已对齐的三维观测融合为带地形特征的局部高程栅格。用于点云回放、感知建图及几何规划接入。
---

# 机载观测高程建图

来源为 [FastDEM](https://github.com/Ikhyeon-Cho/FastDEM/tree/ce73b676f75c5f436333e5966762444124c5b241) v0.3.1，BSD-3-Clause，提交 `ce73b676f75c5f436333e5966762444124c5b241`。适配程序直接调用上游 C++ Kalman 融合、栅格和地形特征提取。

## 准备

要求 C++17、CMake、Eigen3、yaml-cpp、spdlog。源码和构建目录保存在任务工作区。已有来源一致的 checkout 可直接传给 CMake。首次获取和编译示例如下。

```sh
src="$PWD/work/FastDEM"
build="$PWD/work/observed-elevation-build"
git clone --depth 1 --branch v0.3.1 https://github.com/Ikhyeon-Cho/FastDEM.git "$src"
test "$(git -C "$src" rev-parse HEAD)" = ce73b676f75c5f436333e5966762444124c5b241
cmake -S "$PWD/skills/observed-elevation-mapping" -B "$build" \
  -DFASTDEM_SOURCE="$src/fastdem" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --parallel 2
```

若 Conda 的 spdlog 使用较新的 C++ ABI，配置阶段可设置 `-DCMAKE_EXE_LINKER_FLAGS="-L$CONDA_PREFIX/lib -Wl,-rpath,$CONDA_PREFIX/lib -Wl,-rpath-link,$CONDA_PREFIX/lib"`。适配方 CMake 兼容 yaml-cpp 的命名空间目标。原版源码调用边界不变。

## 调用

`observed_elevation <scans.txt> <grid.csv> [width_m height_m cell_m]`。输入文本首行为帧数，每帧先写点数，再写对应数量的 `x y z` 行。全部坐标为同一重力对齐局部系的米制点，每帧应使用该帧的新鲜位姿与静态外参投影。定位换 epoch 时重建输入和地图。网格以局部原点为中心。

使用 `lidar-scan-odometry` 时，将其 `Estimate.pose` 左乘当前 epoch 初始本体到重力对齐局部系的变换，再右乘当前传感器到本体的外参。由此将同源时戳的传感点投影到建图系。本体起始重力姿态由公开 IMU 或现有定位上下文提供。

输出列为 `x,y,height,low,high,slope,step`。未知格保留 NaN，可交给 `terrain-footprint-planning` 的 `SupportGrid.from_fastdem`。当前入口使用恒定传感噪声、关闭 raycasting，适用于已经投影且原始射线原点缺失的点云。2.5D 每格只有一个支撑高度假设，多层重叠、地图偏移和机器人自遮挡需要调用方处理。

适用与验证边界见 `CAPABILITY.json`。实测回放来自机载传感器的仿真采证。未知栅格不会被补成可通行区域。
