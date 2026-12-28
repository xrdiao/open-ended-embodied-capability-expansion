# Franka Emika Panda 固定机械臂工位接口
仅仿真。robot/ 内为公开 Menagerie Panda 7轴机械臂、原生两指 Hand、网格与许可；固定安装在桌面，基座坐标 mount 与机器人模型世界原点一致。本工位配备外置 RGB-D 相机，不是 Panda 出厂内置相机。
各 run 使用独立本机 ROS 2 Humble 域。
- /control/status、/control/position、/control/velocity、/control/low_level、/control/hold 使用 std_srvs/srv/Trigger。status 返回关节顺序、限位、夹爪及工具帧、当前模式、指令计数和仿真时间 JSON。初始 hold；调用对应模式切换。hold 捕获实测位置。
- /command 使用 std_msgs/msg/String 的 JSON，字段 stamp_ns 是 time.time_ns() Unix 墙钟纳秒，接收时须未过250ms、非未来且严格递增；op 表示命令类型。0.5墙钟秒命令失联恢复实测位置保持。命令模式互斥。
- 位置模式：op=joint，q 为7轴 rad；op=gripper_width，width_m 是双指总开口0–0.08m；op=gripper，value 为单元素数组，原生指令0–255（增加表示张开）；op=cartesian，tool=0、xyz 单位m、可选 quaternion_wxyz（单位四元数），目标为 hand 框架，单次局部移动≤0.10m，旋转≤0.25rad，内部局部IK保持或追踪姿态，无任务规划或自动避障。
- 速度模式：op=velocity，dq 7轴 rad/s，模拟范围±0.4rad/s。低层模式：op=pd，q,dq,kp,kd,tau 均7轴，单位rad、rad/s、Nm/rad、Nm/(rad/s)、Nm；dq±2，kp 0–300，kd 0–40；力矩限幅见 status；位置伺服退出，应用PD、前馈和刚体重力补偿后限幅。未模拟原厂闭源摩擦补偿、碰撞反射及固件。
- /joint_states（JointState）包含具名关节位置、速度、力矩/力；两指直线关节为m、m/s、N；/gripper_state（JointState）提供总开口、开口速度及模拟腱力；/joint_effort_command 记录低层限幅用户力矩。物理时间步2ms，名义100Hz控制回调，每次5步。状态与TF使用ROS墙钟时间；有效速度随渲染负载而变。
- /tf（TFMessage）提供 mount→hand、mount→overhead_optical、mount→oblique_optical。hand为公开模型手腕工具坐标系，两指指垫中心可由本体模型与实测开口计算；光学轴为右、下、前。
- /camera/overhead/image_raw、/camera/oblique/image_raw（RGB8）；对应 /camera/overhead_depth/image_raw、/camera/oblique_depth/image_raw（32FC1，沿光轴深度m，范围0.1–8m外NaN）。各路 camera_info 给实际无畸变内参，640×480，名义2墙钟Hz。sensor-data QoS；RGB与depth同一次渲染回调时间戳，TF用近时刻反馈。场景真值与物体语义位姿不公开。
