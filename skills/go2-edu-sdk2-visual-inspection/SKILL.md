---
name: go2-edu-sdk2-visual-inspection
description: 用 Go2 EDU SDK2 仿真的公开里程计、机载点云和 JPEG 选择巡检视点并测读半圆刻度表。
---

# Go2 EDU SDK2 机载巡检

适用于提供 `rt/sportmodestate`、`rt/utlidar/cloud`、SportClient 和 VideoClient 的 `go2_edu_sdk_core_v1` 仿真。使用工作区 SDK2、NumPy、SciPy 和 Pillow。传感器安装偏移取自公开 Go2 模型。使用其他本体或接口时先核对外参、话题、点格式和姿态坐标约定。

## 采集与运动

在授权工作区启动仿真，使用启动回执中的 Domain ID。入口通过 `lo` 连接 DDS，发送机体系速度并用估计位姿闭环跟踪调用方选择的局部路点。运行期间保持唯一运动控制者。

```bash
source ./env.sh
python -B skills/go2-edu-sdk2-visual-inspection/sdk2_inspect.py "$DOMAIN" work/inspection_bus work/inspection_capture
```

向总线目录写入新的 JSON 请求，写完后原子重命名为 `NAME.request`。入口生成 `NAME.reply`，保存机载 JPEG、点云 NPY 和估计位姿 JSON。支持下列请求。

- `{"action":"stand"}` 起立并取帧。
- `{"action":"scan","yaws":[0.5,1.0]}` 在站立位置转向多个局部航向并取帧。航向以弧度表示。
- `{"action":"path","points":[[1.0,0.0],[1.3,0.2,0.5]],"speed":0.30}` 前往已检查的局部路点并取帧。每点可附最终航向。坐标以米表示，速度以米每秒表示。命令超时、姿态异常和反馈超时触发停车。
- `{"action":"snap"}` 取当前帧。
- `{"action":"down"}` 停车并伏地。随后写入总线目录的 `quit`，再用工作区接口结束仿真。

`sdk2_cloud_map.py MAP.jpg CLOUD.npy ... --bounds XMIN XMAX YMIN YMAX` 把点按原地观测高度投影到启动里程计系。先观察再选路，给机身宽度、脚步和里程计漂移留余量。可见高差、障碍和遮挡需要从新视点确认。路点入口依赖调用方筛查路线。点云和图像各自保存最近的位姿记录，适用于停稳采样。

## 读表

对当前近景 JPEG 标记针根所在半圆的两个端点和内侧刻线。输入 JSON 包含 `crop` 原图矩形 `[left,top,right,bottom]`、查看裁切时使用的整数 `zoom` 和 `marked_ticks`。后者的键为实际刻度数值，值为放大裁切图中的 `[u,v]` 像素。标出两个端点及至少五个内侧刻线的笔画中心，并在 `major_ticks` 中列出较长刻线的数值。脚本复用 `analog-gauge-reading` 的红针拟合和角度插值，用两种刻线长度的中心拟合平面单应矩阵，再把针轴两端校正到表盘平面。适用于等角、顺时针、覆盖 180 度且有红色针的表盘。读数精度按图像分辨率和多视角复核结果填写。

```bash
export PYTHONPATH="$PWD/skills/analog-gauge-reading:${PYTHONPATH:-}"
python -B skills/go2-edu-sdk2-visual-inspection/sdk2_read_semicircle.py FRAME.jpg MARKS.json READING.json
```

读数 JSON 留存原图 SHA-256、刻线标注、针轴、单应矩阵、像素拟合残差和相邻刻度区间。使用原图复放可核对每个读数。

## 验证

在平地练习验证 DDS 回环、起立、短距前行和双传感器采集。在正式 EDU 仿真使用相同 SDK2 接口，依据机载点云和图像选择路线，完成坡道和平台上的三个巡检站接近，取得三张可读机载 JPEG。用逐帧原图及 SHA-256 复放三项数字结果，三个主要视点的刻线中心拟合均方根误差均小于 0.25 像素。两块表用另一个视角复核了整数读数。原地偏航和慢速短移会产生位置漂移，位置与末端航向分段跟踪在后续蓝色标记接近中验证。能力文件仅保留通用程序与验证范围。

## 通过 RA 远程巡检

RA 的 `run_command` 回执有 64 KiB stdout 上限。传回图像预览时，可用 Pillow 将机载 JPEG 缩小、裁切或合成联系表，压缩后以单行 Base64 返回，检查 `stdout_truncated` 后再解码。测量在远端使用完整原始 JPEG，将原图、SHA-256 和刻线像素坐标保存在本次证据目录。使用放大或裁切的预览定位刻线时，记录变换，以便换回原图像素坐标。

对有清晰深色刻线的浅色盘面，可先在原图标出每条刻线的近似中心，再在各自的小窗口内对深色像素取亮度差加权质心，最后交给 `sdk2_read_semicircle.py` 拟合和读针。窗口大小依刻线长度和原图分辨率选择，避开盘沿、数字标签和针。保留质心、拟合残差和原图以便复算。近景裁掉端点时，优先取得完整表盘；表盘横向出框时可先用 `scan` 微调航向。路点超时后可用 `snap` 重新读取停车后的位姿和点云，再据可见空间选择下一路点。

此流程来自一次陌生场景的 Go2 EDU SDK2 正式仿真。三幅表盘原图在远端复算通过，刻线拟合 RMS 最大为 0.13 像素。其中一只表盘另有一幅不同视角的近景，两次测读相差约 0.04 个刻度数值单位。验证范围为可读的红针、深色刻线和等角半圆盘面。
