# OCE 原中继恢复 · e37a85ad

适用范围为原核心八项 O1/O2。正式初态和原截止时间由 sysu 原 broker 管理。每个新席经原四席准入锁，原入站请求、出站回包和 native 终态分别持久保存，无需从上一个 Codex 回合的内存恢复。

## 恢复原请求

- 从 lihe 的 channel/mail/<seat> 确认请求号与本地是否仍等待。从 sysu 相同席位的 inbox、outbox、private 和物理 PID 核对。既有回包只取原字节。原 inbox 已接收时只读取回包。
- 对确认达到原墙钟期限且原 broker 已退出的末包，在 sysu 的 core8 运行 `python3 -B channel/impl/oce_closed_recovery.py <seat> <request-file> --observed-waiting-native`。此选项只用于确已在 lihe 观察到的原请求号。命令从原终态签封生成未执行闭局，回包经正常 RD 送到 lihe 相同邮箱。已有回包时返回原字节。
- 通过 RD 的原 transfer 回执继续 PAUSED 传输。按 manage_transfer 返回的 next_call 使用原 transfer_id。新版原中继按稳定请求 ID 从原工具回执恢复，保留自动审批拒绝原文。对持久拒绝的原请求不重送。
- 对真实两端终态归档原 native 文件，清点在途并重算 summarize_oce.py --write、audit_oce_pairing.py、audit_oce_transport.py。C1 和其他任务不在该入口。

## 断点与权限

Fusion 已确认连续三个原生回合为 stopped。最近一次取消使 V8 控制器消失，脱离启动调用的 sysu 原仿真与 lihe 原生求解仍各自计时。现有回执无法进一步定位取消来源。

在 sysu 用 detached PID 1034465 启动独立 P08 MuJoCo 练习。首个 RD 调用结束后，通过后续正常批准的 RD 调用完成公开 describe、practice_reset、state 与保持当前模拟器设定值的一次控制，步数 0→1，余量 1400→1399，目录中无 formal。单步 RD 回执为 19211932-25a2-456c-adcf-f950086fa9b8，原文件在 sysu:core8/channel/recovery-e37a/p08-practice/held-setpoint-proof.json。该证明覆盖脱离启动调用的模拟器和受审批的单次闭环。后续的新请求依然需要经 RD 逐包审批，当前可见接口没有经过核验、可在主控回合被取消后继续提交这些审批的后台入口。当前固定暂停新冻结席，P01/P02/H07 还需独立确认模拟器端点获批。

channel/admission-readiness.json 在两端保留上述状态。等待正常审批机制下的后台入口或等价回执，再按任务放行。原预算、正式初态、判据和总并发 4 继续生效。
