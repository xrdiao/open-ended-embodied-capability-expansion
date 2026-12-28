# OCE P01 + storage 三条件十八席试点：协议

2026-12-18。本文是执行前冻结的协议/预注册。环境、18 个席工作区与预检已完成。用户将原“每任务每条件 1 席（6 席）”改为“每任务每条件 3 席（18 席）”；此前没有启动任何正式求解席。

## 1. 问题与规模

在 G1 三条件最小试点之外，补充两个 Panda 任务：P01（LIBERO spatial task 0）和 storage_tidy_001（桌面收纳并盖盖）。每个任务 A0（裸）、A1（＋通用 meta-skill）、A2（＋通用辅助设施）各 **3 个新求解席**，共 **18 个新求解席**。每个求解席只提交一个冻结候选，在对应任务的 **3 个冻结初态**上各正式重放一次，共 54 次正式起点评估。

这是探索性试点：每条件每任务 3 席，样本仍很小，不能可靠估计条件内方差。报告按任务、条件、席、初态逐格原始计数与每格 3 席汇总；不能单独作为因果效应或“OCE 优于 VLA/RUA”的统计结论。

## 2. 任务、初态与预算

### P01

- 目标：`Pick the akita black bowl between the plate and the ramekin and place it on the plate`。
- 本体/环境：Franka Panda，LIBERO `libero_spatial` task 0，OSC_POSE 20 Hz，原物理步上限 220。
- 正式初态：索引 **2、3、4**，沿用 core8 已冻结的初态与哈希；练习初态：索引 **0**（不进入正式分母）。
- 结果判据：原 LIBERO 谓词；机器人服务在一次正式运行中到达原谓词即内部记录成功。
- 已有对照（只作任务背景，不进本十八席）：V1 SmolVLA 1/3、R0 本地 RUA 变体 0/3；R1 原版缺测。
- 不复用 core8 已暂停 O1/O2 的记录或席。

### storage_tidy_001

- 目标：`帮我把桌上的物品收好，并盖上收纳盒。` 完成后松手并保持盖子稳定闭合。
- 本体/环境：Franka Panda，原 `storage_002` 场景的盒、盖、物品几何与评估器不变。
- 正式初态：`state0`（原布局 0°）、`state1`（+20°）、`state2`（-20°）；练习初态：`state4`（+40°；不进入正式分母）。另备 `state3`（-10°）供已有的 VLA/RUA 5 席基线使用，不进入本 OCE 十八席。
- 物理步上限 36000（20 Hz 下 1800 仿真秒）；原 storage 评估器 `storage_review`，要求最终语义状态 PASS（含盖子松手后稳定闭合）。
- 原 storage 任务族的旧运行是历史预接条件，不作本试点基线；storage 的现役 VLA/RUA 各 5 席基线由独立队列运行，不混算。

### 初态证据

- P01 正式搬运 2/3/4 以及练习 0 的 `start_state_sha256`、初始图像 RGB 哈希与 core8 `panda-freeze` 一致；详见 [preflight/verified.json](preflight/verified.json) 与 [preflight/initial_states.json](preflight/initial_states.json)。
- storage 正式 state0/state1/state2 与练习 state4 的模型 SHA-256 与 `INITIAL_STATES.json` 一致；初始评估均为 FAIL；详见同一预检文件。

## 3. 条件

- **A0 裸**：只给任务、授权设备、公共设备工具与网络；工作区仅 `TASK.txt`；无 meta-skill、无 AGENTS.md、无技能库、无 cap、无 artifact store。`instructionSources=[]`。
- **A1 ＋meta**：A0 + 一份冻结的通用 meta-skill 文档 `META_SKILL.md`；工作区仅 `TASK.txt` 与 `META_SKILL.md`；`instructionSources=[]`。
- **A2 ＋辅助**：A1 + 通用框架辅助设施（AGENTS.md、skills、cap、artifact_store、env.sh、work、evidence 等），与 G1 试点同一通用模板；`instructionSources=["/scene/AGENTS.md"]`。
- 三条件使用相同任务文本（每任务各一份）、相同设备工具 schema（shell/robot/result/submit）、相同预算、相同练习/正式初态、相同公共机器人通道、相同评估器；每席独立线程、工作区和设备域，席间不共享，不带历史工作区或历史能力库。
- 工作区模板与逐席文件哈希见 [preflight/lihe-WORKSPACES.json](preflight/lihe-WORKSPACES.json)。

## 4. 模型、预算与联网

- 原生 Codex 会话：`gpt-6.2-sol/high/default`，每席从首次设备操作起 3300 秒；开放联网（通过设备 shell/robot 的公开网页代理）。
- `shell` 在 sysu 的 `/work` 运行 Bash，单次最长 150 秒；`robot` 启动一个全新的模拟机器人并运行 Bash，P01 单次最长 90 秒、storage 单次最长 180 秒。设备请求结果用 `result` 加同一 request 取回。
- 每个 `robot` 调用都从该任务的固定练习初态开始；`robot` 调用期间公开机器人通道在 `/run/public/robot`，接口见 [INTERFACE_p01.md](INTERFACE_p01.md) / [INTERFACE_storage.md](INTERFACE_storage.md)。
- 正式评估时，用已冻结的 `/work` 中的普通可执行文件 `run.sh` 在 sysu 的独立沙箱和全新模拟器上重放；P01 每个正式起点限 90 秒，storage 每个正式起点限 900 秒（同时受 36000 步/1800 仿真秒预算约束）。正式运行不得联网下载。
- 单次操作超过设备时限由设备进程终止；到时自动冻结已有普通文件 `run.sh` 的工作区；无 `run.sh` 记未交付。

## 5. 公共机器人与评估边界

- 公共通道只有 `/run/public/robot`（observe/step）与接口文档；不暴露 `storage_review` 或 private 状态。P01 的 `episode_closed` 只表示该模拟回合不再接受动作；需要求解者用机载观测自行判断任务是否完成。storage 的 `rejected_actions` 是控制器拒绝累计数。
- 公共接口给 8D 末端位姿/两指位置、256×256 RGB 图像、20 Hz 7D 归一化动作；平移单位 0.05 m、旋转单位 0.5 rad、夹爪 -1 开/+1 闭。这是三条件共同的授权控制通道，不计作 A2 辅助设施。
- 求解端不得读取/修改设备入口和机器人侧、私有状态、评价器或其他席；不得按试次硬编码正式初态。正式运行器只用本机回环网络与机器人服务。

## 6. 席、顺序与并发

- 席位：每任务每条件 3 席，共 18 席。按三轮轮次固定顺序：每轮依次 `p01-a0`、`storage-a1`、`p01-a2`、`storage-a0`、`p01-a1`、`storage-a2`，分别加轮次后缀 `-1`、`-2`、`-3`（例如 `p01-a0-1` … `storage-a2-3`）。这是预先固定的顺序，不是随机化；顺序效应需在解释时保留。具体顺序见 [SEATS.json](SEATS.json)。
- 最多同时开 2 席；自动协调器按上述顺序放行，每席独立通道；冻结与正式评估结束后才关闭该席。
- 固定 18 席，不自动补位；设施中断单列，不计方法失败；有效席分母按实际完成正式评估的席计。

## 7. 评估与报告口径

- 提交：求解端用 device 的 submit 主动冻结；或 3300 秒到时自动冻结。冻结工作区后不能再改。
- 正式评估：对每个正式初态独立运行 `bash run.sh`；候选必须在该起点 `rc=0` 且任务判据 PASS，才算该起点**严格通过**。P01 判据为原 LIBERO 谓词；storage 判据为原 storage 评估器的最终语义 PASS。
- 逐起点记录：rc、任务状态、严格通过、动作轨迹/机器人结果、初始状态哈希、wall/仿真时间、输出、拒绝动作数（storage）。
- 席结果：三个正式起点全部严格通过才是“三起点严格通过”；报告同时给出逐起点原始计数、设施中断、方法失败与报告语义复核。
- 不把这 18 席的结果并入 G1，不改写 G1 的任何冻结记录/结果；也不与 storage 的 VLA/RUA 基线混算。

## 8. 已完成的环境预检

- 原生 Codex 十八席 probe：全部 `verified`；A0/A1 `instructionSources=[]`，A2 `instructionSources=["/scene/AGENTS.md"]`；产物在 lihe `probe-native/`，归档到 [preflight/lihe-probe-native.tar.gz](preflight/lihe-probe-native.tar.gz)。
- sysu：P01 和 storage 的初始状态/模型哈希预检通过；`/run/public/robot` 的 observe/step 路径、设备 `shell`（含公开网页代理）、设备 `robot`、正式 judge 合成候选在 P01/storage 三初态上的重放路径均已跑通。
- 2026-12-18 用户授权启动 18 席；启动后使用 systemd 后台协调器，最多并发 2 席，结束后写入 `dispatch/BATCH_TERMINAL.json` 与各席 `eval/<seat>/terminal.json`。

## 9. 入口

- 任务/初态清单：[SEATS.json](SEATS.json)、[TASKS.json](../minimal_extension_20261217/TASKS.json)、[storage INITIAL_STATES](../../scenes/panda_storage_tidy_001/INITIAL_STATES.json)。
- 环境代码：本目录 `device.py`、`host.py`、`task_host.py`、`robot_server.py`、`storage_env.py`、`robot_cli.py`、`recovery-v1/`。
- lihe 求解端：`/home/lihe/atest/oce-panda-minimal-20261218/`（`seats/`、`recovery-v1/native.py`、`recovery-v1/background.py`）。
- 预检与冻结：`preflight/`、`preflight/lihe-WORKSPACES.json`、本文件与 `freeze.sha256`。
