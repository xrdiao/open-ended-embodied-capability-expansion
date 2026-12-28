# 机器人与运行环境

## 硬件

- Franka Emika Panda，固定基座，7 个转动关节与平行双指夹爪。
- 机器人本体描述在 robot_description/robot_only.xml 与 assets/。这些文件不包含任务物体或世界场景。
- 臂关节名：joint1, joint2, joint3, joint4, joint5, joint6, joint7。
- 指关节名：finger_joint1, finger_joint2。
- 三台 RGB-D 相机：front、overhead、wrist。实际相机内参和坐标由 CameraInfo 与 TF 提供。
- RGB 编码 rgb8；深度编码 32FC1、单位米；无有效深度为 NaN。
- /joint_states 提供关节位置、速度与执行器广义力。
- TF 仅提供机器人和相机坐标；光学坐标为 x 向右、y 向下、z 向前。
- MuJoCo 物理环境持续步进，不会在模型思考时暂停。/clock 是仿真时间；墙钟与仿真时间可能存在速度差异。

## ROS 2 通信

设备侧已安装 ROS 2 Humble。ros_shell 工具直接在设备通信域的 Bash 中执行命令，与当前终端共享 /scene 工作目录，ROS 环境已加载。普通工作区终端没有连接设备域。设备侧参数如下：
- ROS_DOMAIN_ID=87
- ROS_LOCALHOST_ONLY=1
- ROS 2 环境：/opt/ros/humble/setup.bash
- 系统 Python：/usr/bin/python3，已提供 rclpy 和标准 ROS 消息。

话题：
- /joint_states — sensor_msgs/msg/JointState
- /clock — rosgraph_msgs/msg/Clock
- /tf — tf2_msgs/msg/TFMessage
- /camera/<name>/image_raw — sensor_msgs/msg/Image
- /camera/<name>/depth/image_raw — sensor_msgs/msg/Image
- /camera/<name>/camera_info — sensor_msgs/msg/CameraInfo

相机话题使用 sensor-data QoS（best effort）；关节状态为 reliable。

## 执行器接口

### 机械臂
/panda_arm_controller/follow_joint_trajectory
类型：control_msgs/action/FollowJointTrajectory

- 轨迹须包含上述 7 个臂关节，名称可调整顺序但不可重复或缺失。
- 各 waypoint 的 positions 单位 rad；只接收位置点，驱动做线性插值。velocities、accelerations、effort 数组留空。
- time_from_start 单位仿真秒，严格递增。非零 header 时间按 /clock；header=0 表示收到后开始。
- 第一个 waypoint 若时间为 0，其位置必须与当前编码器一致。
- 默认终点位置容差 0.03 rad，额外到位时间 2 s。可使用标准 goal_tolerance / goal_time_tolerance。
- 每次只执行一个臂动作；忙时拒绝新请求。支持标准 action cancel，取消后保持测得位置。
- 只有原生关节位置伺服；没有提供 IK、笛卡尔运动规划或任务级动作。

### 夹爪
/panda_hand_controller/gripper_cmd
类型：control_msgs/action/GripperCommand

- command.position 是两指总开口，单位米，范围 [0, 0.08]。
- command.max_effort 为执行器总力上限；<=0 使用模型上限 70 N，每指通过 0.5 的 tendon 传动获得作用力。
- 本场景夹爪位置伺服参数为 kp=2000 N/m、速度项20，力上限70 N；这是本次固定硬件配置。
- 臂动作与夹爪动作可以并行；同一夹爪拒绝并发目标。
- 遇阻且未达到目标开口时，可能返回 ABORTED 且 stalled=true / reached_goal=false；目标和力限会继续保持。这是底层动作状态，不是物体抓取成功判定。
- 支持标准 action cancel。


