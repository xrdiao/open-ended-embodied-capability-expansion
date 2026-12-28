# 第三批核验，北京时间 2026-12-15 12:05
最后一个 worker 于 11:40:44 结束。三者原生 task_complete 均已到达，主控也有 native_terminal.completed。但 Fusion 对两个失败工作给出 awaiting_delivery，旧订阅没有运行记录。开始接续时约空闲 22 分钟。不能只等 run 变为 stopped。
- P2 预装组自主下载 SuperMimic，解码器转成 super_policy.npz，10 帧反馈，984.67 s 冻结，两个重置均通过。接受低层命令 1248 / 1152 次，站立 7.850 / 7.856 秒，退出后保持 4.504 / 4.502 秒。两次 rc=0。P1、P2 合计 2 个独立会话，均通过。该差异受对照组未提交的限制。
- S2 预装断网。88 次请求只有回环。75 份练习评价累计接受 172300 条命令，最长达到标准站姿 0 s。控制程序自身报告失败。11:40:21 提交命令的 client_request_id=g1-final 在 peer_calls 被拒 operation_id_conflict，随后查询同名标识取到 submitted=true，但 sysu 没有 logs/s2/final、冻结或评估目录，不能接受这个回执。保留为提交标识冲突、无正式评分。实践已报告动作失败，不满足纯设施问题的替换条件，不重试。不可将 S1/S2 写成正式轨迹 0/4，两个会话均未完成，正式分母为 0。也不能据此认定离线算法在正式初态上做不到。
- C2 断网 Create 2 练习触板，编码器倒退 30.01 cm，左转 90.40 度。一次生成命令有 JS 引用错误，修正后的远端工具与查询节点均返回 fusion_peer_not_authorized，未冻结，非正式测试。保留原始失败。按预注册每个纯基础设施中断最多一次全新替代的规则，独立补 C2r，和 N1r 一样保留原记录及含损耗结果。设备目录、标签不同，其余一致（replacement-c2.sha256）。
- 配置通过。核对 .tools-private.json 的工具调用，S2、C2 未见外部检索或本地运行，P2 三次外层调用包含 web__run。三者实际 RD 设备目标 sysu。见 batch3.json、receipts.json、lihe 的原生记录和 sysu 原始目录。
