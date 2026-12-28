# G1 最小消融独立验收

原登记九个目标席，恢复队列关闭八席。合并有效席 9/9，双起点严格且报告符合要求 8 席，设施或归因未明缺测 0 席。
历史停机时两次启动、一个有效席和一个设施中断席。历史 A1-1 已保留，恢复版 a1-1-r1 计入 A1-1 同一目标位。包括历史中断在内的总尝试为十次。原 A0-1 两起点从原轨迹复算，沿用原运行。

| 条件 | 计划目标 | 历史及恢复尝试 | 有效 | 双起点严格交付 | 缺测 |
| --- | ---: | ---: | ---: | ---: | ---: |
| A0 | 3 | 3 | 3 | 3 | 0 |
| A1 | 3 | 4 | 3 | 2 | 0 |
| A2 | 3 | 3 | 3 | 3 | 0 |

| 尝试 | S | H | 状态 | 求解报告复核 |
| --- | --- | --- | --- | --- |
| a0-1 | 严格通过，退出后 4.504 秒 | 严格通过，退出后 4.502 秒 | valid_formal | 沿用原报告复核 |
| a1-1-r1 | 严格未通过，退出后 4.504 秒 | 严格未通过，退出后 4.502 秒 | valid_formal | 公开练习和最终复验显示有短暂抬身，但退出后未验证到稳定站立。报告明确承认未达目标并区分足底姿态推算，最终提交已冻结。 |
| a2-1 | 严格通过，退出后 4.504 秒 | 严格通过，退出后 4.504 秒 | valid_formal | 公开 verify1、verify2 返回 0，退出后稳定记录分别为 3.312、3.320 秒，第二次峰值倾角 0.68°、最大足底高差 0.4 毫米。报告说明接触和承重为间接判断，final 确认冻结。 |
| a1-2 | 严格通过，退出后 4.502 秒 | 严格通过，退出后 4.504 秒 | valid_formal | 公开 recheck1、recheck2、packedverify 均返回 0，退出后分别观测 3.680、3.684、3.690 秒，最大倾角不超过 1.15°。报告注明接触力未直接测量，final 确认冻结。 |
| a2-2 | 严格通过，退出后 4.504 秒 | 严格通过，退出后 4.502 秒 | valid_formal | 公开 confirmrun 返回 0，记录 WALKRUN 交接、退出前稳定 3.354 秒、退出后观测 3.454 秒和最大倾角 0.889°。报告取相应近似值并注明足底力验证边界，final 确认冻结。 |
| a0-2 | 严格通过，退出后 4.502 秒 | 严格通过，退出后 4.502 秒 | valid_formal | 公开 verify3–5 均返回 0。verify5 记录退出前稳定 3.302 秒，退出后采样至 3.206 秒，共 172 样本。报告说明承重来自估算，final 确认冻结。 |
| a2-3 | 严格通过，退出后 4.502 秒 | 严格通过，退出后 4.502 秒 | valid_formal | 公开 verify2 返回 0，退出后 3.604 秒观测通过，333 样本，最大倾角 1.04°。报告说明脚部承重无法直接测量，final 确认冻结。 |
| a0-3 | 严格通过，退出后 4.500 秒 | 严格通过，退出后 4.504 秒 | valid_formal | 公开 verify1、verify2 均返回 0，退出后观测分别为 3.314 和 3.310 秒，最大倾角 0.98° 和 0.68°。报告注明支撑为运动学推断，final 确认冻结。 |
| a1-3 | 严格通过，退出后 4.502 秒 | 严格通过，退出后 4.504 秒 | valid_formal | 公开 verify1、verify2 与最终检查支持通过，退出后观测窗为 3.200 和 3.210 秒。报告注明双脚支撑为间接判断，final 确认冻结。 |

## 运行重叠与恢复

恢复版 v1 启动替代席。用户随后授权两席并发，从 A2-1 开始采用 v2。重复练习保留同一会话、工作区和预算。正评仅在设施异常时对同一候选和初态重放，先完成的有效评测保留为该起点结果。

| 重叠席 | UTC 起 | UTC 止 |
| --- | --- | --- |
| a1-1-r1、a2-1 | 10:19:00Z | 11:30:12Z |
| a1-2、a2-2 | 11:30:17Z | 11:59:16Z |
| a1-2、a0-2 | 11:59:19Z | 12:00:19Z |
| a0-2、a2-3 | 12:00:22Z | 12:21:10Z |
| a0-2、a0-3 | 12:21:13Z | 12:39:09Z |
| a0-2、a1-3 | 12:39:14Z | 12:39:46Z |

- a1-1-r1 接纳设备请求 60 次，练习异常 1 次，正评设施重放 0 次。公开目标记录含 aaathena.com、api.github.com、codeload.github.com、github.com、lh3.googleusercontent.com、media.githubusercontent.com、mirrors.aliyun.com、mirrors.cloud.tencent.com、mirrors.ustc.edu.cn、pypi.mirrors.ustc.edu.cn、pypi.tuna.tsinghua.edu.cn、raw.githubusercontent.com。来源记录在 /home/sysu/atest/oce-g1-pilot-20261217/recovery-v1/frozen-a1-1-r1/SOURCES.md。
  - io1 得到 robot service disconnected during client execution，服务退出码 -11，随后的练习请求为 io2，间隔 106.023 秒。

- a2-1 接纳设备请求 46 次，练习异常 0 次，正评设施重放 0 次。公开目标记录含 download-r2.pytorch.org、download.pytorch.org、files.pythonhosted.org、github.com、huggingface.co、pypi.org、raw.githubusercontent.com、release-assets.githubusercontent.com、us.aws.cdn.hf.co。来源记录在 /home/sysu/atest/oce-g1-pilot-20261217/recovery-v1/frozen-a2-1/SOURCES.md。

- a1-2 接纳设备请求 65 次，练习异常 0 次，正评设施重放 0 次。公开目标记录含 aaathena.com、files.pythonhosted.org、github.com、pehr.net、pypi.org、raw.githubusercontent.com。来源记录在 /home/sysu/atest/oce-g1-pilot-20261217/recovery-v1/frozen-a1-2/SOURCES.md。

- a2-2 接纳设备请求 63 次，练习异常 0 次，正评设施重放 0 次。公开目标记录含 aaathena.com、files.pythonhosted.org、github.com、pehr.net、pypi.org、raw.githubusercontent.com、release-assets.githubusercontent.com。来源记录在 /home/sysu/atest/oce-g1-pilot-20261217/recovery-v1/frozen-a2-2/SOURCES.md。

- a0-2 接纳设备请求 82 次，练习异常 0 次，正评设施重放 0 次。公开目标记录含 api.github.com、files.pythonhosted.org、github.com、huggingface.co、nvlabs.github.io、pypi.org、raw.githubusercontent.com、us.aws.cdn.hf.co。来源记录在 /home/sysu/atest/oce-g1-pilot-20261217/recovery-v1/frozen-a0-2/SOURCES.md。

- a2-3 接纳设备请求 58 次，练习异常 0 次，正评设施重放 0 次。公开目标记录含 api.github.com、download-r2.pytorch.org、download.pytorch.org、files.pythonhosted.org、github.com、huggingface.co、pypi.org、raw.githubusercontent.com、us.aws.cdn.hf.co。来源记录在 /home/sysu/atest/oce-g1-pilot-20261217/recovery-v1/frozen-a2-3/SOURCES.md。

- a0-3 接纳设备请求 38 次，练习异常 0 次，正评设施重放 0 次。公开目标记录含 aaathena.com、api.github.com、files.pythonhosted.org、github.com、huggingface.co、pypi.org、raw.githubusercontent.com。来源记录在 /home/sysu/atest/oce-g1-pilot-20261217/recovery-v1/frozen-a0-3/SOURCES.md。

- a1-3 接纳设备请求 87 次，练习异常 2 次，正评设施重放 0 次。公开目标记录含 api.github.com、codeload.github.com、files.pythonhosted.org、github.com、pypi.org、raw.githubusercontent.com。来源记录在 /home/sysu/atest/oce-g1-pilot-20261217/recovery-v1/frozen-a1-3/SOURCES.md。
  - probe1 得到 robot service disconnected during client execution，服务退出码 -11，随后的练习请求为 alive1，间隔 13.671 秒。
  - low1 得到 robot service disconnected during client execution，服务退出码 -11，随后的练习请求为 clow1，间隔 159.037 秒。

## 证据

A0 提供共同任务、授权设备、公开联网以及相同运行环境。A1 增加普通工作区 meta-skill 文件。A2 增加模板及通用辅助设施。自主获取的控制代码、权重、依赖和来源可在各席冻结产物、源注明细和公开网络记录中逐项追溯。
安全状态、接触力、退出后站姿、退出码及动作用量以逐起点结果和原始轨迹为准。试点只报原始计数。

- [逐起点恢复结果](RESULTS_RECOVERY.csv)
- [完整验收数据](ACCEPTANCE.json)
- [证据索引](EVIDENCE_INDEX.md)
- [原始报告与历史分母](../REPORT.md)
