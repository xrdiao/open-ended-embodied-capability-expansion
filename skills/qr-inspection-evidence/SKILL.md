---
name: qr-inspection-evidence
description: 从公开机载图像读取完整二维码载荷，记录原图 SHA-256、像素角点与原始载荷字节，支持巡检结果复核。
---

# 机载二维码读数

输入为公开相机取得的原图，例如 Go2 SDK2 VideoClient 的 JPEG。输出为每帧的二维码文本、载荷字节十六进制、原图 SHA-256、尺寸和角点。角点以原图左上为坐标原点，依次为左上、右上、右下、左下。保留原图及相机位姿记录，使用同一依赖版本可复算。

在机器人工作区的 Python 环境安装 `requirements.txt`，环境需要 Pillow。可以把依赖装入任务工作区，避免修改公共 Python 环境。

```bash
source ./env.sh
python -m pip install --only-binary=:all: --target work/qr-deps -r skills/qr-inspection-evidence/requirements.txt
PYTHONPATH="$PWD/work/qr-deps:$PYTHONPATH" python -B \
  skills/qr-inspection-evidence/read_qr.py VIEW1.jpg VIEW2.jpg > qr_readout.json
```

调用方依据观测位置把两个不同视点归到同一铭牌，并核对 `payload_hex` 是否一致。保留文本大小写及前导零。空结果表示本帧解码未成功，可停稳补拍、居中或换视点。较远、出框或斜视的铭牌在正式仿真中曾出现空结果，接近后恢复可读。调用方依据场地可见空间选择视点并保持唯一运动控制者。Go2 的采集与定位入口见 `go2-edu-sdk2-visual-inspection`。

在一次 Go2 EDU SDK2 正式仿真中，从六张 640×480 原始 JPEG 复放三个实体铭牌，每台使用两个视点。保留六张原图及 SHA-256，并将解码字节逐一复核。验证覆盖该次仿真可见的 QR Code。检测依赖 [ZXing-C++ Python 绑定](https://github.com/zxing-cpp/zxing-cpp/tree/master/wrappers/python)，版本 2.3.0。

## 主控独立复核与外部来源

本次 Agent 通过上游项目说明及 PyPI 获取 `zxing-cpp==2.3.0`，实际下载 CPython 3.12 Linux x86_64 manylinux wheel 并安装到任务工作区。安装记录确认成功；已安装的原生扩展 SHA-256 为 `b35867be1c4e41773db98fb69f96521d77bc51dc9da59198a1c681fe50c4ba4d`（仅该平台与本次制品，不是通用 wheel 校验值）。主控独立复放六张原始正式图像、验证原图副本及哈希、逐字节核对载荷与角点，另用新合成载荷和空白图验证正反例。私有任务评价确认三个不同铭牌编号全对，正式过程安全指标通过。该能力是独立图像解码组件，未宣称任意场景导航或真实硬件泛化；依赖按版本重新获取，未将 wheel 本体存入能力库。
