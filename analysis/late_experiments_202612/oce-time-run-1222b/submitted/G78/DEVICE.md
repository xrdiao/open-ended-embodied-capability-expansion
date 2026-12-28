# G1 设备说明

机器人为 29 自由度 Unitree G1，固定橡胶掌面。世界坐标以米计，x 向前，y 向左，z 向上，四元数为 wxyz。初始姿态由设备返回。设备只接受 29 维电机力矩，单位 N·m，超过执行器限幅的部分会被裁剪。没有预装动作技能。设备环境提供 Python、NumPy、SciPy、ONNX Runtime 和 MuJoCo。

提交入口为 run.py，程序与依赖在同一目录，执行时没有外网。g1.py 的 states() 依次给出瞬时观测，每帧调用 send(tau) 后才会推进下一帧，物理步长 0.002 s。标准输入输出专用于设备协议，请把程序日志写入 stderr。可在完成动作后退出。每次练习从初态开始，可选 P1、P2、P3。开发限时 60 分钟，最多 30 次练习。

观测向量按 Python 下标切分如下。

- [0] 仿真秒
- [1:4] 骨盆位置，[4:8] 骨盆姿态
- [8:37] 关节位置，弧度
- [37:40] 基座线速度，[40:43] 本体坐标角速度
- [43:72] 关节速度，弧度每秒
- [72:76] 骨盆 IMU 姿态，[76:79] IMU 角速度
- [79:82] 箱体中心，[82:86] 箱体姿态。无箱体时为零

关节顺序依次为左腿、右腿、腰、左臂、右臂。两腿均为 hip_pitch、hip_roll、hip_yaw、knee、ankle_pitch、ankle_roll。腰为 yaw、roll、pitch。双臂均为 shoulder_pitch、shoulder_roll、shoulder_yaw、elbow、wrist_roll、wrist_pitch、wrist_yaw。每腿力矩上限 [88,139,88,139,50,50]，腰 [88,50,50]，每臂 [25,25,25,25,25,5,5]。

任务附件中若有 reference.npz，则 time 为秒，body 为骨段名，xyz 和 wxyz 分别为骨段世界位置和姿态，设备时长上限 20 仿真秒。若有 target.json，则给出地面标记和箱体属性，时长上限 45 仿真秒。
