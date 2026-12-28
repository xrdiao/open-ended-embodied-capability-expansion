# ANYmal C 基础模拟接口

robot/ 为公开本体及机载传感器安装模型。站立和速度控制复用公开 ANYmal C 运动策略；ROS 2 为通用模拟适配，不是 ANYbotics 官方私有控制软件、固件或真实话题契约。启动为站立保持。仅仿真，不连接实机。

- source ./env.sh；./start_robot.sh 返回 run 与 ROS domain；source ./ros_env.sh 使用本地 ROS 域；./stop_robot.sh 关闭仿真；./status_robot.sh 查看状态。
- /cmd_vel（geometry_msgs/Twist）：高层机体系速度，x 前、y 左、z 上；linear.x/linear.y 为 m/s，angular.z 为 rad/s。模拟限幅分别 ±0.5、±0.3、±0.4；内置速度过渡，0.4 仿真秒失联请求减速至零和站立保持。
- /control/{stop,stand,crouch,damp,low_level,high_level,get_mode}（std_srvs/Trigger）：停止速度运动、起立、下蹲、阻尼、释放至低层、恢复高层、查询控制模式。姿态过渡与控制权释放需先停止移动。低层模式下高层速度指令不生效，高层模式下低层指令被拒绝。stop 在低层清除命令并进入阻尼；阻尼不保证四足站立。get_mode 返回 JSON，包含 mode、phase、holding 与低层统计；服务成功仅表示请求接受。
- /joint_command（std_msgs/Float64MultiArray）：仅低层模式接收；data 为固定顺序的 60 个浮点数，依次为 q[12]、dq[12]、kp[12]、kd[12]、tau[12]。关节顺序 LF、RF、LH、RH，每腿 HAA、HFE、KFE。单位 rad、rad/s、Nm/rad、Nm/(rad/s)、Nm；执行力矩 tau+kp*(q-q_measured)+kd*(dq-dq_measured)，按模型限幅。kp∈[0,150]、kd∈[0,15]、|dq|≤30、|tau| 不超过模型力矩限幅；有位置增益时 q 须在模型关节范围内。可独立使用位置、速度、力矩或组合控制。每个物理步执行，500 Hz；0.5 仿真秒未收到有效命令则清除并进入阻尼。命令时间由本机接收时刻计算，无厂商私有 CRC。
- /joint_states（sensor_msgs/JointState）：角度、速度、执行器力矩；/joint_states_full（control_msgs/DynamicJointState）：具名 position、velocity、acceleration、effort；/foot/contact_force（sensor_msgs/JointState）：LF、RF、LH、RH 法向接触力 N；/imu/data_raw（sensor_msgs/Imu）：带模拟噪声和偏置的角速度、加速度。以上 500 Hz 仿真时钟。IMU raw orientation 不提供姿态真值。
- /odom（nav_msgs/Odometry）：起始局部坐标系下的接触运动学和陀螺估计位姿、速度；姿态见 orientation。/foot/kinematics（sensor_msgs/JointState）以 LF_x、LF_y、LF_z 等 12 个具名分量提供足球中心相对机身位置和速度；/body_height（geometry_msgs/PointStamped）point.z 为基于足端及姿态的机身高度估计；/control/mode（std_msgs/String）及 /clock、/tf：50 Hz。无世界位置或目标真值。
- /camera/front_rgb/image_raw、/camera/rear_rgb/image_raw：rgb8；/camera/{front_depth,rear_depth,left_depth,right_depth}/image_raw：32FC1 光轴深度（米，无效 NaN）；对应 camera_info 内参。640×480，标称 10 Hz；实际取决于订阅与负载。/lidar/points（sensor_msgs/PointCloud2）：lidar_link XYZ float32 米，360°、16 垂直角度、2° 方位间隔、0.15–30 m，标称 10 Hz。
- /tf 提供 odom_estimate→base_link 及机载传感器外参，相机坐标为 *_optical。相机、LiDAR、IMU、关节及足端话题使用 sensor-data QoS；里程计、TF、命令使用可靠 QoS。上述频率、参数、噪声及控制实现均为模拟近似，非实机标定。未实现厂商特有速度档位、自动避障、导航、建图、跌倒恢复等高级功能。
- 可选练习：./practice_robot.sh start [--model robot/scene.xml] [--seconds 300]；./practice_stop.sh；./practice_robot.sh status。可自行在工作区构建通用练习模型；可选 robot/follow_practice.xml 及同名 .motion.json。正式环境不公开目标状态。正式最多 4 次、每次最多 1800 仿真秒；练习最多 60 次、累计 10800 秒、单次最多 300 秒；sysu 共用一个仿真实例资源。
