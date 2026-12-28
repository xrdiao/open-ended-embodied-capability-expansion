# OCE P01 + storage 十八席测试环境

2026-12-18。**每任务每条件 3 席，共 18 席**（用户将原 6 席改为 18 席）；环境与协议已冻结，运行状态见 [RUN_STATUS.md](RUN_STATUS.md)。协议见 [PROTOCOL.md](PROTOCOL.md)。

## 分工

- **lihe**：原生 Codex 求解席、工作区模板与自动协调器（`/home/lihe/atest/oce-panda-minimal-20261218/`）。
- **sysu**：仿真、公共机器人通道、设备入口与正式评估（本目录），原始记录在 `/home/sysu/atest/oce-panda-minimal-20261218/`。
- lihe 协调器在 sysu 要求下按固定顺序一次最多开 2 席，通过私有 TLS 中继转发 device 请求；自动冻结、正式重放三初态并归档。

## 当前已完成

- 十八席配置与顺序：[SEATS.json](SEATS.json)（三轮，每轮依次 `p01-a0`、`storage-a1`、`p01-a2`、`storage-a0`、`p01-a1`、`storage-a2`；席位分别加 `-1`、`-2`、`-3`，例如 `p01-a0-1` … `storage-a2-3`）。
- P01/storage 两套 `TASK.txt`、公共接口文档、A0/A1/A2 工作区模板和逐席副本；哈希清单 [preflight/lihe-WORKSPACES.json](preflight/lihe-WORKSPACES.json)。
- sysu 设备入口 `device.py`/`host.py`、仿真机器人服务 `robot_server.py`/`storage_env.py`、正式评估器 `task_host.py`、私有中继 `recovery-v1/peer_server.py`。
- 预检：[preflight/verified.json](preflight/verified.json)、初始状态与首帧/模型哈希、十八席原生 Codex probe 全部通过（A2 instructionSources=`["/scene/AGENTS.md"]`，A0/A1 为空）。
- 运行路径 smoke：设备 shell（含公开网页代理）、设备 robot、正式 judge 合成候选在 P01/storage 三初态上的重放均已跑通。

## 启动方式（用户已授权启动十八席）

1. 确认 sysu 中继仍在运行（当前端口 18547；状态文件 `/home/sysu/atest/oce-panda-minimal-20261218/dispatch/peer-listener.json`）。若 sysu 重启：

   ```bash
   cd /home/sysu/atest/franka_agent_trial/analysis/panda_minimal_20261218/recovery-v1
   python3 -B peer_server.py 18547 > peer.log 2>&1 &
   ```

   并更新 lihe `recovery-v1/private-link/peer-listener.json`（或直接复制该状态文件）。

2. 在 lihe 启动自动协调器（它会自动按顺序放行十八席，最多并发 2 席，无需人工逐席操作）：

   ```bash
   cd /home/lihe/atest/oce-panda-minimal-20261218/recovery-v1
   python3 -u -B background.py
   ```

   建议用用户级 systemd 运行；脚本 `start_batch.sh` 已准备好。

3. 结束后查看 lihe `recovery-v1/dispatch/BATCH_TERMINAL.json` 与 sysu `eval/<seat>/terminal.json`。

## 约束

- 不自动补位；失败/基础设施中断分别记录。
- 正式评估只用冻结的 `run.sh`；不得改判据、初态与预算。
- 不修改 G1、core8、storage VLA/RUA 基线的任何原始记录。
- 本批次是十八席（每格 3 席）探索性试点，不能单独估计条件因果效应。
