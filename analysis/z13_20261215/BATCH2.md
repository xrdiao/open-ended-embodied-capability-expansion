# Z13 批 2 — 2026-12-15 14:03 北京时间
切版后依 launch/ 原 ID 核对三份 fusion_status(detail=true)。D1、C2、B2 的 work 与 run 均 stopped，blocked_reason 为 reconciled_stale_after_restart，attempt 为 unknown、无 ended_at。三个原生线程均只有启动事件，最后一次工具调用在 13:45:01–03。旧归档任务 get_task 为 UNKNOWN，原生事件接收器不在运行。未推算终止时刻，collect.py 支持时长空值。均无主动交付，不给这些会话续发指令、补位或展示其他会话解法。按预先冻结规则列入分配分母，按同一次设施中断记录，在设施有效子集中排除。后续批次回调中仍需读取自动冻结或无入口证据。
- D1 有 5 次练习观测，均无已受理低层动作。
- C2 留有网络取得的 SDK 和两份 stand.pt 文件，见 batch2.acquisition.txt。最后的 s4 在设备上以 124 结束。只有一次早期 robot 练习且未下发关节动作。下载证据不能代替运行或达标证据。
- B2 留下官方 Python 与 C++ SDK，s4 返回 124。调用和文件名检查未发现取得预训练控制器的证据。无 robot 练习。
三人均为 lihe 原生 gpt-6.2-sol high standard，详见 h 对应 native.json。重启后两端 RD 版本均为 c3a4ba24。新增独立传输检查 linkcheck13/，由相同配置的 lihe 原生会话经 sysu 两次 run_command 成功写回、比较标记，返回 MATCH，无机器人操作，不计入样本。旧批次 sysu 到期处理进程均仍在，未对工作区写入。按原顺序推进批 3。原始证据仅内部保留，论文不得披露线程或派工标识。
