# M1 原版 OpenClaw 与原生 Codex 分离路径核对

文档支持所需的客户端与机器人端分离。T03 的 sysu 机器人侧已部署并联调。跨机 Gateway 模型与实际 ROSClaw 工具同回合调用仍需端到端验证，因此 T03 与 Q03 的正式 10 个 M1 席位仍是缺测。

- lihe 可由 OpenClaw 的官方 Codex harness 启动本地原生 app-server。官方模型目录列出 `openai/gpt-6.2-sol`，OpenClaw 可按模型配置 `agentRuntime.id: "codex"`。复用 lihe 原生登录需显式选择同机 `appServer.homeScope: "user"` 并保持账号路由一致。该路径读取当前原生登录状态，支持独立线程。此处没有导出凭据、修改账号、安装 Gateway 或调用模型。正式准入需从新原生 turn 核验模型 `gpt-6.2-sol`、reasoning `high` 与 Standard/default 请求。UI 显示仅作配置佐证。 [官方模型目录](https://docs.openclaw.ai/providers/openai/models) · [原生 Codex 认证](https://docs.openclaw.ai/providers/openai/runtimes)
- 官方 Codex harness 支持把 OpenClaw 所拥有的动态工具调用回交给 Gateway。作者的 ROSClaw 插件支持 `transport.mode: "rosbridge"` 和配置 `rosbridge.url`，用 WebSocket 将发现、发布、订阅、服务与相机操作发往机器人端。可保留 lihe 上的模型调用和传输，ROS 2、操作执行、仿真与分析留在 sysu。lihe 端只给 ROSClaw 动态工具所需的原生会话权限，按用户原生审批继续。 [OpenClaw 动态工具](https://docs.openclaw.ai/plugins/codex-harness/runtime-behavior) · [锁定的 ROSClaw 原版传输说明](https://github.com/ROSClaw/rosclaw-plugin/blob/21d69a7dce3498a77688e730ff1863ce0649516c/README.md)
- 项目当前需要在 sysu 的同席独立网络内提供 ROSClaw ROS 2 工作区、作者要求的 ROS discovery/manifest 服务和原版 rosbridge。另需主控提供从 lihe 到这一席原版 Rosbridge 的授权 WebSocket 通道，以及一条从新建原生 Codex turn 经 ROSClaw 工具抵达同席服务的调用回执。现有公开 JSON relay 服务于独立求解组，协议为逐行 JSON；原版 ROSClaw 需要 Rosbridge WebSocket。这两套协议当前没有已验证的互通层。 [作者团队 ROS 2 源码](https://github.com/ROSClaw/rosclaw-ros2/tree/735c5abb315c798e3f7c678b4ed8d3fb9c030d9f)
- T03 同场应保留 Burger 的原生 LaserScan、里程计、驱动使能服务及带时戳的速度发布。正式准入前验证原插件能发现、调用且维持原限制。Q03 的作者配置消费 ROS 压缩图像与速度话题，冻结 Go2 场景实际为 SDK2 RGB JPEG 与原生运动 API。需要透明的 SDK2–ROS 适配，把物理控制和真实 RGB 保留在 sysu，另记传感配置变化。替换原插件工具执行路径时单列适配。当前两项均未通过端到端原版准入，未使用替代模型或替代场景。

取证物来自 sysu 的 `baselines/upstream/` 与固定 ROSClaw 源码。OpenClaw 查询时 HEAD 为 `3d4572d194e580e9ca7e2a9df71ebe0a1a943801`，其文档获取时间与字节摘要已留档。ROSClaw meta、ROS 2 和插件提交见 `admission.json`。OpenClaw 项目支持模型配置的事实与当前项目拥有可运行的实际后端是两项独立核验。当前没有进行后者的测量。

## 已运行的 T03 机器人侧

[部署、复跑与故障恢复](m1-deploy/README.md)记录 ROS Humble 下的原版 ROSClaw 和 rosbridge 2.0.9。原版 `Twist` 与冻结 Burger `TwistStamped` 的同名冲突已复现。独立练习单列原版配置加透明消息适配，实测原版 manifest、LaserScan、驱动使能、一次带时戳原生驱动接收与停止。Unix socket 透明 WebSocket 已本机验证。主控持有 lihe Gateway 及跨机 RD 传输任务。
