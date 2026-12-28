# Go2 SDK2 模拟接口
robot/ 是公开本体和机载安装模型。sdk/ 是原版 Unitree SDK2 Python 源码及示例，sdk_deps/ 为预装依赖；两者可按需使用。此环境模拟 EDU 基础通信和运动功能，不是闭源商用固件的逐项复刻。
- 启动回执及 ros_env.sh 提供 SDK domain；在本机使用 ChannelFactoryInitialize(domain, "lo")。仅仿真，不连接物理机器人网络。
- `rt/lowstate`（约 500 Hz）：IMU、关节、足力、CRC，SDK 原生顺序；`rt/sportmodestate`（约 50 Hz）：局部估计位置/速度、姿态、机身高、足力/足端状态；初始坐标相对启动时刻，有估计误差，无全局位姿或地图。当前未模拟电池/温度等字段，默认值不表示有效测量。
- SportClient：StandUp、StandDown、BalanceStand、Move(vx,vy,vyaw)、StopMove、Damp、SpeedLevel。Move 以机体系 m/s 与 rad/s 输入、无应答、0.4 s 命令失联停止移动；速度档 -1/0/1 对应模拟器速度范围，非厂商实测上限。RecoveryStand 仅支持未跌倒的起立范围。未实现的高级特技返回不支持。
- MotionSwitcherClient：CheckMode、ReleaseMode、SelectMode("normal")；ReleaseMode 在伏地或阻尼模式且关节速度足够小时可进入低层。低层 `rt/lowcmd`：SDK CRC、q/dq/kp/kd/tau，FR/FL/RR/RL 顺序，500 Hz 电机循环；0.5 s 指令失联进入阻尼。高低层模式互斥。
- `rt/utlidar/cloud`：模拟机载 XYZ 点云，360°、24 个垂直角度、约 10 Hz；本体安装位置见 robot/。`rt/utlidar/switch` 支持 ON/OFF。
- VideoClient.GetImageSample：机载前视 RGB JPEG，640×480，约 10 Hz。没有 RGB-D、外部相机、私有场景或语义真值。ObstaclesAvoidClient：可选的速度指令近场障碍停止，未实现厂商完整绕障/位置导航。
- RobotStateClient 的 ServiceList、ServiceSwitch；SDK 其他服务或高级动作可能未实现，不把默认字段视为真实数据。
