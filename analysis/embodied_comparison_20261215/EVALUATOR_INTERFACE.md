# Shared evaluation interface

共享接口 path=analysis/embodied_comparison_20261215/exchange/<每例随机名>/。评估进程写 observation.json，含 status=ready、turn（从0）、robot、task、state（8维）、images（agentview/robot0_eye_in_hand 对应 PNG 文件名）、remaining_control_steps、previous_request_error（可空）。求解端覆写预创建 action.json 为 {"turn":0,"actions":[[0,0,0,0,0,0,-1]]}，每请求1–20个归一化7维向量，或 {"turn":0,"done":true}。只允许访问该目录，等新 turn，结束 status=closed 且无分数。目录中的 CONTROL.md 记录控件。

共享评估命令：在本实验目录运行 `bash run.sh peer --index N --exchange exchange/<随机名> --out results/peer`，N=0/1/2/3 代表 spatial/0 init 0/1、object/0 init 0/1。每例单进程。等 exchange 的 observation.json 出现 ready 后再启动盲测；可用 `--wall-seconds`，默认 900。原始评分仅写 results/peer（不要给求解端路径）。物理 smoke 将在资产/依赖完成后自动启动，当前资产通过官方直连下载。
