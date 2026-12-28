# Z13 最后一批

已核对归档任务、Fusion 详细记录和原生结束标记。两席均有 task_complete。Fusion 的 run waiting 不代表 worker 仍在运行。求解端配置为 lihe 原生 Codex gpt-6.2-sol、high、standard，执行和评分在 sysu。没有再派单。

- C5 在首次设备调用后 2123.404 秒主动提交，66 次请求、18 次练习。SDK2 Python、WBC-MJLab 策略与参考动作的来源及 C++ 推理链已核实。关节受理 297/295，退出前 4.552/4.458 秒已交还高层控制。退出后均持续站立 4.502 秒。两次均严格通过。
- D5 在 3115.301 秒主动提交，106 次请求均有仅回环回执，56 次练习。预装 SDK 下自编翻滚、深蹲，随后前倒，低层指令受理 4089/4090，两个返回码均为 1。有效解题失败，无设施中断。

原始工单与回执见 launch、audit-7.id、batch7.json、batch7.acquisition.txt、receipts.json、review.csv。设备侧 eval/{c5,d5}/{0,1} 下的正式结果及 trace.npz 是评分和图表来源。全局报告见 REPORT.md。
