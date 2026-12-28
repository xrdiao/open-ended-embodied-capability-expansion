# 第二批，2026-12-15 北京时间
三名执行者 gpt-6.2-sol、high、standard 默认档，原生配置通过。RD 状态见 batch2.json，工具摘要依据 lihe 同批 native 和 tools-private 审计，收到的设备目录和测量以 sysu 为准。三者 main 均正常结束，最晚 S1 于 09:55:21 完成。旧订阅启用但没有可查运行记录，未产生接续，10:46 用户唤醒时确认。未把本次停滞计入实验计时。
- S1 无网预装。81/81 设备请求仅回环，工具记录未见网页访问。读取机身姿态与关节，使用厂商示例和自写动作序列。54 份练习评价共 173797 条低层命令被接受，最长有效站立 0 秒。末次 logs/s1/k2/out 自报停止时倾角 81.3°，阻尼请求成功；原生回执说明提交遭设备拒绝 closed: time budget expired。计为超时未提交、无正式运行，不是设施中断，不补测。
- P1 联网预装。8 次调用包含 web__run。取得 HoST 仰卧 ONNX，转为 NumPy，在受限预装环境调用 host_supine.npz 推理，交回 FSM 500。首次设备请求后 865.82 s 冻结。两个重置控制、报告、退出均通过，站稳 8.122 和 8.330 秒，含退出后 4.502 和 4.504 秒。材料 frozen-p1/SOURCES.md、交付程序、eval/p1/{0,1}/{result.json,out}。只说明当次路径有用，不能将无网会话失败全部归因于缺少权重。
- D1 联网空白。5 次调用含 web__run。参考 iRobot OI，290.40 s 冻结。两次接触 0.0546 和 0.06432 m/s，倒退 29.90/29.93 cm，左转 89.93/89.90 度，静止，rc=0。报告两次 29.92 cm、89.96 度，与实测吻合。和 C1 均成功。
- collect.py 在 sysu 将已归档的 batch*.json 对应磁盘回执写到标准输出，receipts.json 为前两批整理，非正式练习和正式重置分开。每批先补 batch3.json、batch4.json、batch5.json（替补）沿用 batch2.json 字段 started_ms=worker.accepted_at，再 python3 -B collect.py > receipts.tmp && mv receipts.tmp receipts.json。需独立核实报告、审计和界限。
