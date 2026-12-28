# R1 OpenRUA 原版同场核查

上游 [terminalworld/OpenRUA](https://github.com/terminalworld/OpenRUA/tree/429a0ea029973a9ee91b92a76b669a70ee3ff42d) 当前可读 checkout 为提交 `429a0ea029973a9ee91b92a76b669a70ee3ff42d`，工作树干净。实际查阅了 `openrua/configs/benchmarks/libero.yaml`、`openrua/configs/simulators/robosuite.yaml`、`openrua/configs/agents/codex.yaml`、`openrua/robot/sim/bridge/ros/controllers.py`。sysu RD 命令回执保留在 `receipts/r1-original-contract.json`。

该版本的原版 Panda 以 JOINT_POSITION 为内层动作空间，ROS 2 提供 Twist、FollowJointTrajectory、GripperCommand。控制器文件明确记录曾试验 OSC delta-EE，关节轨迹残差达到约 0.23 rad，随后采用关节内环。原版 LIBERO 配置发布 640×480 相机并使用 Jazzy、Cap-X 与 MoveIt 组成接口。本批冻结的是 OSC_POSE，公开 256×256 双 RGB 与八维末端状态。改成原版控制内环或扩大相机输入会更改同场条件。保持共同物理需要人工实现新的 ROS/OSC 适配和传感器约束，协议要求将这种方式另列为适配版。原始任务和资产未替换。sysu 本次 PATH 探查未找到 Docker、Podman 或 ROS 2 CLI，也未发现 /opt/ros。Codex 是仓库原生可选后端，后端选项本身不能消除物理契约差异。

预登记十个 R1 原版席位为结构性缺测，实测分母为 0。人工实际投入为 0 人工分钟，已产生原版接口核查与记录的 Agent 工作。新增一套经过实测的同场适配器需要独立实现 ROS 消息与 OSC 动作转换，过滤原始传感器并验证步数、初态及判分，尚无适配版实测。R0 作为单列本地变体。
