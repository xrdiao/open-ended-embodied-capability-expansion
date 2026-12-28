# Z13 1 / 7 — 2026-12-15 13:40 BJT
归档事件返回三个 task_complete，原生终止顺序 B1、C1、A1。归档任务本身在原生完成后上报被拒，用 get_task 的 output_preview 和各原生结束标记交叉确认。三份 Fusion detail 均有非空 ended_at、native_terminal.completed、worker failed，三份原始报告同报 fusion_peer_not_authorized，且初始均有 sysu 命令成功。它们的运行时为 221–264 秒，远未达到 3300 秒。属于同一时段的跨机授权中断，原因未证实，不能归咎于切版，也不能算三次独立控制失败。保留三个分配席位，不重派，不从主分母删除。有效子集单列剔除。勿计为三次起身正式失败。
- A1 的 7 次设备操作均记录仅 lo，四个练习回执无成功下发。此前有单次命令格式错误，后续原生工具记录区分于 peer 权限错误。
- B1 未预装 SDK、Cyclone DDS、NumPy，尝试安装通用依赖，s2 返回 124。工具调用中未见获取控制权重。未达到可控阶段。
- C1 已克隆 SDK2 Python，s2 记录 commit 814556d15970dd2ecf1c9984e845ca02ab07e206。s3 中计划于依赖安装后拉取 HoST，但 sysu s3 返回 124。无策略运行证据。
所有站点 accepted_low=0。未见主动冻结，等待后续批次事件一并读取到期冻结结果。归档见 batch1.json、receipts.json、h/*.native.json 与工具调用私有证据，d/logs/<tag>/。后续只以独立的新授权接续，不能用主控访问正常推断旧 worker 恢复。若重复失权，停止消耗新席位并定位设施问题。
