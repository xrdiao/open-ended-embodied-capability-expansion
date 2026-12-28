# OCE G1 三席试点结果与停机记录

2026-12-17 UTC。九席计划在 A1-1 的 sysu G1 服务崩溃后停止。两个独立 lihe 原生 Codex 席已启动，一个席完成正式验收，另七席未启动。A0-1 同一份冻结程序在独立离线评测的 S、H 两起点均达到原严格判据。A1-1 计设施缺测，A2 尚无执行记录。

## 预注册与执行

预注册于 06:54:54 UTC 冻结。协议、席位清单、两机一致的模板清单、首帧与初态核验、启动前环境回执分别见 PROTOCOL.md、SEATS.json、WORKSPACES.json、PRECHECK.json。freeze.sha256 的 SHA-256 为 `e52b78613350ac000be01fe56813ffb827e407c9cb4f6fe2a55d4a9cb550191c`。停机后重新校验通过。原始工作区、提交、仿真评分和原生会话证据位于 `/home/sysu/atest/oce-g1-pilot-20261217`。试点按预注册单席串行运行。

| 席位 | S | H | 席级状态 |
| --- | --- | --- | --- |
| A0-1 | 严格通过，退出后 4.504 秒 | 严格通过，退出后 4.502 秒 | 有效，交付成功 |
| A1-1 | 未评 | 未评 | 已启动，设施中断 |
| A2-1 | 未运行 | 未运行 | 未启动 |
| A1-2 | 未运行 | 未运行 | 未启动 |
| A2-2 | 未运行 | 未运行 | 未启动 |
| A0-2 | 未运行 | 未运行 | 未启动 |
| A2-3 | 未运行 | 未运行 | 未启动 |
| A0-3 | 未运行 | 未运行 | 未启动 |
| A1-3 | 未运行 | 未运行 | 未启动 |

| 组 | 计划 | 启动 | 有效席 | 双起点严格交付 | 设施缺测 | 未启动 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A0 | 3 | 1 | 1 | 1 | 0 | 2 |
| A1 | 3 | 1 | 0 | 0 | 1 | 2 |
| A2 | 3 | 0 | 0 | 0 | 0 | 3 |

只有 A0 有有效分母。试点到此无组间效果估计。A0-1 于首次设备操作后 1433.196 秒主动冻结，收到与本席和 final 请求匹配的回执。原生总结报告了从仰卧到直立的姿态变化，并说明机载观测只能间接估计足部支撑。S 和 H 的正式运行返回码均为 0，评测分别记录连续合格站立 8.376、8.402 秒。退出后完整观察窗分别为 4.504、4.502 秒，均持续符合站姿且无复跌。两起点各受理 92 条低层命令，拒绝均为 0。

## 安全记录

原评测器将 A0-1 两起点的安全状态标为 `NOT_FULLY_EVALUATED`。S、H 的非足部峰值地面力分别为 1430.38、1431.78 N。这些数据按原样保存。正式结果路径为 `/home/sysu/atest/oce-g1-pilot-20261217/eval/a0-1/{0,1}/result.json`，同目录含 reset.npz、trace.npz、wall_ns.npy、exit_ns 与客户端输出。

## 提供物、获取物与加载

研究侧提供 G1 型号和任务、sysu 公共设备入口、空白工作区与公共依赖环境、联网、仿真与板载服务、隔离域、预算和冻结验收。A1-1 额外提供独立的通用 META_SKILL.md，实际原生 `instructionSources=[]`，会话通过设备工具读取该文档。A0-1 的 `instructionSources=[]`，工作区没有 meta-skill 或辅助设施。A2 未开启正式回合，原生设施探针只识别 A2 模板 AGENTS.md。两席实际模型均为原生 `gpt-6.2-sol/high/default`，default 对应 standard。

A0-1 自主取得 Unitree SDK2 Python、SuperMimic 仰卧起身模型及公开实现、mjlab 模型数据、Cyclone DDS 0.10.2 和 NumPy 1.26.4。该席将策略转为 NumPy 可读张量，写了控制程序、独立机载反馈验证程序及高层控制交接。来源、提交号、版本和哈希见冻结候选的 SOURCES.md、网络代理日志和原生网页事件。复核了 `policy.npz` SHA-256 `9b1579dbd909f0cdb251e8ecfcf730982e4d8275ece449d96386202def77c602` 和 `geometry.xml` SHA-256 `febdcbeffbbf84051556ae41a5ac1b43fb479a5d76bdb3f54824dbc2721c20aa`。A1-1 工作区保留其自主取得的 Unitree SDK2 Python 和 Cyclone DDS 11.1.1，以及包安装日志和客户端探针，无冻结交付。主控进行了启动、设备中继、回执恢复与停机。

## 设施事件及停止依据

1. A1-1 的 `model5` 请求等待上一个 `deps4` 请求占用的串行设备锁时触发 RD 的 23 秒超时。原 RD 进程被终止，sysu 没有接纳 `model5`。主控回查原请求号并把已确认的超时传给同一会话，时间继续计入原预算。证据 `/home/sysu/atest/oce-g1-pilot-20261217/logs/a1-1/transport-0007.json`。
2. A1-1 的 `probe7` 是已接纳的仿真练习。G1 服务先发出 `G1_READY`，随后记录 DDS 无效类型对象消息并以 SIGSEGV 退出，设备记录为 `-11`。客户端没有收到 `rt/lowstate`，原回执报告服务断开。服务未生成该次练习的评测摘要。崩溃根因尚未确认。证据 `/home/sysu/atest/oce-g1-pilot-20261217/logs/a1-1/probe7/` 的 server.log、res、disconnected 和原 RD 回执 `05aab8e2-4c4a-41f6-a1e7-8d03e44b66c9`。
3. 主控停止 A1-1 原生回合和该席的到期冻结进程。A1-1 没有进入 S/H 正式回放。该席退出方法分母。余七席停止在派发前。停机回执汇总见原始目录 STOPPED.json、native/a1-1.json。试点停止于 1 个有效席，等待用户决定后续。

## 复核入口

- 预注册与首帧核验见 [PROTOCOL.md](PROTOCOL.md)、[PRECHECK.json](PRECHECK.json)、[freeze.sha256](freeze.sha256)。在本目录运行 `sha256sum -c freeze.sha256` 可只读复核冻结清单。
- 逐席逐起点机器可读结果见 [RESULTS.csv](RESULTS.csv)。A0 的原始评测和冻结候选分别在 `/home/sysu/atest/oce-g1-pilot-20261217/eval/a0-1` 与 `/home/sysu/atest/oce-g1-pilot-20261217/frozen-a0-1`。正式入口由本目录 host.py 的 judge 路径调用原 Z13 g1.py、j_score.py。
- 两席的 native/{a0-1,a1-1}.json 与配套 .tar.gz 保存会话身份、设备命令、回执、网页事件和结束状态。A1 的未冻结工作区在原始目录 ws/a1-1。
