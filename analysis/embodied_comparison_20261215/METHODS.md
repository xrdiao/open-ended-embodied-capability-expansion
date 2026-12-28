# 方法与适配记录

三组共用 LIBERO 固定场景与初态、原始 BDDL 成功谓词和同一 Franka Panda 控制器。评估端每执行一次 env.step 计一个物理控制步。数据以 trace.jsonl、result.json 和 rgb/ 中的输入帧为准。独立 smoke 试次与准备失败排除在正式分母外。

| 项目 | SmolVLA | 本地 RUA 变体 | OCE 通用 Agent |
| --- | --- | --- | --- |
| 决策模型 | LeRobot SmolVLA 公开 LIBERO 微调检查点 | Qwen3-VL-4B-Instruct Q4_K_M 与 Q8_0 视觉投影器，经 llama.cpp 本地推理 | lihe 独立原生 Codex gpt-6.2-sol，高推理档、standard |
| 人工提供的适配 | 双相机键映射、八维状态、官方归一化、固定 OSC_POSE 动作接口 | 双相机与同状态、绝对位姿工具格式、通用 OSC_POSE 跟踪器、动作反馈 | 双相机与同状态、公开归一化 OSC_POSE 通道与机器人型号 |
| 人工提供的任务动作 | 无高层技能。模型从 LIBERO 示教训练得到动作策略 | 无任务技能。绝对目标经过人工提供的通用跟踪器 | 无任务技能。求解端可以自行编程并提交控制块 |
| 推理和动作预算 | 50 动作预测，执行前 10，最多 220/280 步，900s | 每次最多 256 生成 tokens，最多 14 次决策，每个绝对目标最多 20 步，最多 220/280 步，900s | 最多 14 次请求，每个动作块最多 20 步，最多 220/280 步，900s |
| 训练依赖 | SmolVLM2 视觉语言依赖和 LIBERO 专项 checkpoint | 通用预训练视觉语言权重，未添加本任务示教或微调 | 通用模型，由隔离求解会话执行 |

SmolVLA 使用 LeRobot 0.4.4 的策略和序列化处理器权重及配置。帧按官方 LIBERO 预处理旋转 180 度，输入状态为末端位置、由四元数转换的轴角和两指位置。权重按配置加载官方 SmolVLM2 依赖。实验用 FP32 执行保留检查点数值。两套件任一策略动作完成时都调用官方谓词，首次判真立即终止。

本地 RUA 变体使用 terminalworld/OpenRUA commit 429a0ea029973a9ee91b92a76b669a70ee3ff42d 的 LiberoLoader。仿真端依照冻结同场要求使用 OSC_POSE，原 OpenRUA 基准配置为 JOINT_POSITION 与 ROS 2 运动接口。决策循环按 JustRUA commit 3a23247c8301cbc1042b5c9427967e8fc15a82e6 的绝对目标、截断机械控制前缀、实测到达误差反馈构建。模型、ROS/末端接口、动力学底座、相机数、深度、上下文、决策数和原生编码工具均有差异。当前模型看到最新两图及逐轮文本动作和状态历史，无深度、像素投影、场景对象真值或任务技能。它使用估计目标位置并通过下一轮观测修订，原生 OpenRUA/JustRUA 数值适用各自发布的专用模型、后端和实验协议。

原 OpenRUA 默认基准组合需要其容器运行环境以及选定的原生 coding CLI/provider。sysu 未发现 Docker/Podman。原 JustRUA 需 RoboDojo/XPolicyLab、GPT-6 Astra 模型账户和 Depth Pro，作者自报原版单例约 12.53 美元。受本任务禁止付费 API 约束，原版和其单独依赖不纳入结果。源码、模型与许可证来源分别为 [OpenRUA](https://github.com/terminalworld/OpenRUA)、[JustRUA](https://github.com/ZefanW/JustRUA)、[SmolVLA LIBERO](https://huggingface.co/lerobot/smolvla_libero) 和 [Qwen3-VL GGUF](https://huggingface.co/Qwen/Qwen3-VL-4B-Instruct-GGUF)。

用户后续冻结为这四个条件。当前协议没有换机器人试次。实际换机差异只能从部署条件说明，包括 SmolVLA 相机、动作、训练检查点适配，以及本地 RUA 的公开控制契约和低层跟踪器适配。
