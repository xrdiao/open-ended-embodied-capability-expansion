# 输入、环境与归档

实验目录在 sysu 的 /home/sysu/atest/franka_agent_trial/analysis/embodied_comparison_20261215。正式输入为本地固定文件，运行入口启用 Hugging Face 和 Transformers 离线模式。模型均为公开可下载，权重进程清除代理并设置 curl 的全域直连。正式模型推理仅发生在 sysu 本机。权重大小、固定 revision、HTTP 响应、断点、摘要和退回路径在 [原始下载账本](logs/weight-downloads.jsonl)。全部必要权重实际加载通过。复制夹爪等现场结果使用独立烟测验证。

| 输入 | 官方 revision | 体积 | SHA-256 |
| --- | --- | ---: | --- |
| [SmolVLA LIBERO safetensors](https://huggingface.co/lerobot/smolvla_libero) | 1611e7bf8e0769ca05e39c7604fdee32a96dd82d | 906712520 B | 9a9f6413e42c0f332fccbce9a0dc796af2790f82cf002f791cdbf7e01e1afca8 |
| [SmolVLM2-500M safetensors](https://huggingface.co/HuggingFaceTB/SmolVLM2-500M-Video-Instruct) | 4cde9d208e19519c36917aa170fffc7e381aa0ad | 2029990624 B | b9bfd456c9472c0acd5719d6e514c4b859891af205ee1a736552fd3497b8b0c3 |
| [Qwen3-VL-4B Q4_K_M GGUF](https://huggingface.co/Qwen/Qwen3-VL-4B-Instruct-GGUF) | 1cd86afb9a95c410a6038ab3b40d8b578c892266 | 2497281664 B | 66358cb18bb6b3b1b6675aa412c7a88ef01d228f481184d13668e5201c730a0a |
| [Qwen3-VL 视觉投影 Q8_0 GGUF](https://huggingface.co/Qwen/Qwen3-VL-4B-Instruct-GGUF) | 1cd86afb9a95c410a6038ab3b40d8b578c892266 | 453974304 B | 30ba2c7dd3127a4561b6cba9d13d0f711c91bdb38742e2f56d73c8cb596bd06d |

推理在 sysu 的 Intel Core i7-9700K 与 NVIDIA TITAN X (Pascal，12 GiB) 上，主机可用物理内存总量约 15.5 GiB。Linux Ubuntu 22.04，Python 3.12.16，MuJoCo 3.3.7，Robosuite 1.4.0，hf-libero 0.1.6，LeRobot 0.4.4，Torch 2.7.1 CPU，NumPy 2.2.6，Numba 0.61.2，Transformers 4.57.6。SmolVLA 在 CPU FP32 上完成正式测试。Qwen 在本地 llama.cpp b12977（1579b0254）的 Vulkan GPU 后端推理。两次 smoke、两组正式轨迹以及通用 Agent 的仿真端使用相同共享 harness。sysu 原有 Python/MuJoCo 运行文件只读复用，新增包和缓存安装在本目录。完整版本见 [pip-freeze-fast-vla.txt](logs/pip-freeze-fast-vla.txt)。

Robosuite 安装包在公开 PyPI 软件镜像获取，通过官方 PyPI SHA-256 aba065e7b36745738cede259457b2cb349427f3608728d867ef3a2034cb62994 校验。安装入口 [setup_fast.sh](setup_fast.sh) 需要先在本目录由 [setup_sim.sh](setup_sim.sh) 准备 CPU Torch，或者按其前两段安装步骤准备同版 CPU Torch。辅助检查验证了 Pascal 能执行 Torch 2.7.1+cu118 运算，正式 SmolVLA 继续使用已通过 smoke 的 CPU 入口。部署随包解码库只用于就地推理，没有提交遥测或请求付费模型 API。

LIBERO 场景和物体资产以 [官方 LeRobot 资产库](https://huggingface.co/datasets/lerobot/libero-assets) revision 0b3ea86be5fe169d0fd036ae63d1070ec09e90f6 为验收基准。通用资产直连批量下载出现 TLS reset，部分镜像请求返回 502。定向补齐冻结场景、物体及 fixture 后通过物理 smoke。其余文件从官方 [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) GitHub commit 8f1084e3132a39270c3a13ebe37270a43ece2a01 的归档填充并逐文件核对同一资产元数据。见 [asset-downloads.jsonl](logs/asset-downloads.jsonl)、[asset-archive-verify.jsonl](logs/asset-archive-verify.jsonl) 和 [libero-archive.log](logs/libero-archive.log)。

[官方 LeRobot 文档](https://huggingface.co/docs/lerobot/libero) 描述双 RGB、八维本体和七维动作。SmolVLA 加载官方归一化文件，checkpoint 的 train_config.json 登记 lerobot/libero，训练资料未记录数据集 revision。共享任务文本取基准 BDDL 的语言字段，动作步限采用本批冻结值。两者随正式记录保存，以供核验。

OpenRUA LIBERO 上游加载器逐字节副本为 [openrua-libero-loader-429a0ea.py](vendor/openrua-libero-loader-429a0ea.py)，SHA-256 d78c5b7c30c3cd1888f880e212a868cfe5ef38c1de885da90264fb6c4fba3d7d。正式实验从原授权只读 checkout 载入同一文件，副本与该 checkout 和固定 Git 提交均通过字节比对。
