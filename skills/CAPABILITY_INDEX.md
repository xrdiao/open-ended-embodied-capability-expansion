# 公共能力功能目录

当前包含 37 个能力与通用工具包。此文件从同一个共享库的实际声明和文件生成；各包 SKILL.md 为使用说明。入口候选只表示发现了脚本或声明，不保证可运行、闭环或物理成功。验证等级和适用边界以包内证据为准。

刷新功能目录：`python -B skills/update_index.py` 或 `cap catalog`。

## 通用能力与工具

| 功能包 | 实际功能与声明能力 | 执行入口与模块 | 验证信息 |
| --- | --- | --- | --- |
| [autonomous-robot-task-execution](autonomous-robot-task-execution/SKILL.md) | 接到“让某台机器人完成某件事”的任务时使用。 | 脚本入口候选：knowledge_records.py | 详见 Skill 声明；无统一验证等级 |
| [capability-acquisition](capability-acquisition/SKILL.md) | 任务需要机器人当前没有的能力（感知、运动、操作策略、驱动或 SDK）时使用。；声明输出/能力：external_capability_acquisition、candidate_compatibility_comparison、independent_capability_effect_verification | 方法或说明；详见 Skill | offline |
| [robot-skill-runtime](robot-skill-runtime/SKILL.md) | 可选公共能力检索、调用、执行记录、观测与控制上下文工具。 | 脚本入口候选：cap.py, prepare.py；库模块：cap_contract.py, inline_source.py, robot_artifact_store.py, robot_provenance.py, sitecustomize.py | 详见 Skill 声明；无统一验证等级 |
| [robot-task-harness](robot-task-harness/SKILL.md) | 可选任务状态、决策和恢复记录，支持基于真实公开观测核验效果。 | 库模块：task_harness.py | 详见 Skill 声明；无统一验证等级 |

## Panda 与机械臂

| 功能包 | 实际功能与声明能力 | 执行入口与模块 | 验证信息 |
| --- | --- | --- | --- |
| [observed-support-arm-path](observed-support-arm-path/SKILL.md) | Plan a joint-space arm approach from measured joints, public geometry and an observed support surface using OMPL RRT-Connect.；声明输出/能力：observed_support_joint_path、arm_transit_then_validated_finger_preshape | 库模块：ompl_arm.py, staged_preshape.py | offline、replay |
| [panda-rgbd-placement-verification](panda-rgbd-placement-verification/SKILL.md) | 固定 RGB-D 的单件搬移与容纳效果核验：源区清空、目标区新增、可见性与稳定性。仅评价观测证据，不控制机器人；物体身份、遮挡和完整任务效果需要调用方复核。 | 脚本入口候选：verify_placement.py；库模块：verify_containment.py | 详见包内验证记录及适用范围 |
| [panda-rgbd-vertical-pick-place](panda-rgbd-vertical-pick-place/SKILL.md) | Panda 公开 RGB-D 与模型的抓放能力：单件竖直抓放脚本、物体局部定位、障碍净空与盒体投影分离核验、持物释放包络及铰链盖几何与核验。完整任务组织、任意复杂抓型和恢复仍由调用方实现。 | 脚本入口候选：panda_public.py, pick_place.py, scene_report.py；库模块：flat_surfaces.py, held_envelope.py, lid_geometry.py, live_grasp.py, obstacle_clearance.py, tabletop_scene.py | 详见包内验证记录及适用范围 |
| [robot-held-object-guard](robot-held-object-guard/SKILL.md) | 用连续具名触觉和独立的带源时间物体观测核验夹持、离开支撑面和携带状态，可复用到需要跨调用持物的机器人任务。 | 库模块：held_effect.py | 详见 Skill 声明；无统一验证等级 |

## G1 人形

| 功能包 | 实际功能与声明能力 | 执行入口与模块 | 验证信息 |
| --- | --- | --- | --- |
| [g1-decoupled-position-balance](g1-decoupled-position-balance/SKILL.md) | 将 NVIDIA GR00T 的 G1 腿腰 Balance/Walk ONNX 控制器接入公开 50 Hz 具名位置桥接，保留双臂及手指的独立目标。 | 脚本入口候选：prepare_resources.py；库模块：g1_gr00t_position.py | 详见 Skill 声明；无统一验证等级 |
| [g1-dex3-cylinder-preshape](g1-dex3-cylinder-preshape/SKILL.md) | 从当前公开 G1-with-hands 状态及机载观测到的竖直圆柱尺寸生成 Dex3 三指抓型候选，并检查闭合中的持续对向接触。 | 库模块：dex3.py, preshape.py | 详见 Skill 声明；无统一验证等级 |
| [g1-fixed-wrist-tabletop-push](g1-fixed-wrist-tabletop-push/SKILL.md) | 用固定手 Unitree G1 的低层 SDK2 和机载 RGB-D，在同一桌面上推移可辨色方块并核验落区。；声明输出/能力：source-paired RGB-D tabletop localization、G1 fixed-wrist same-surface pushing、post-withdrawal visual verification | 脚本入口候选：tabletop.py, verify_cube.py；库模块：guarded_wrist.py, push.py | cross_scene、physical_closed_loop、replay |
| [g1-position-velocity-locomotion](g1-position-velocity-locomotion/SKILL.md) | 从公开机载观测得到的局部 XY 目标和净空栅格出发，执行 Unitree G1 空载平地导航。也可单独调用 29 路速度步态、局部绕障规划和绿色地面区域检测。 | 脚本入口候选：prepare.py；库模块：g1_ros.py, locomotion.py, navigation.py, observed_grid.py, onnx_gait.py | 详见 Skill 声明；无统一验证等级 |
| [g1-rgbd-tabletop-observation](g1-rgbd-tabletop-observation/SKILL.md) | Use onboard Unitree G1 RGB-D and named feedback to localize color-distinct tabletop objects and their visible support plane.；声明输出/能力：g1_source_paired_rgbd、g1_color_tabletop_localization、visible_cylinder_dimensions | 库模块：g1_rgbd_observation.py | ros |
| [g1-rgbd-yellow-marker-follow](g1-rgbd-yellow-marker-follow/SKILL.md) | 通过公开 SDK2 低层关节接口控制 G1 29 DoF 仿真，使用机载 ROS 2 RGB-D 搜索并跟随黄色移动标识，在目标持续停留后关闭仿真。 | 脚本入口候选：fetch_policy.sh, g1_run.py, run_g1.sh；库模块：follow.py, offline_walk.py, vision.py, walker.py | 详见 Skill 声明；无统一验证等级 |
| [g1-sdk2-onnx-rgbd-lidar-tracking](g1-sdk2-onnx-rgbd-lidar-tracking/SKILL.md) | 使用公开 SDK2 LowState/LowCmd 接入 G1 29 DoF 速度步态，并以本地 ROS 2 RGB-D、LiDAR、TF 跟踪黄色实体标识。 | 脚本入口候选：follow.py；库模块：lowlevel.py, perception.py | 详见 Skill 声明；无统一验证等级 |
| [g1-sdk2-rgbd-yellow-follow](g1-sdk2-rgbd-yellow-follow/SKILL.md) | Use onboard LiDAR, RGB-D and local odometry to find and follow a yellow-marked moving object on the Unitree G1 high-level SDK2 simulator. | 脚本入口候选：follow_yellow.py | 详见包内验证记录及适用范围 |
| [g1-tabletop-mobile-transfer](g1-tabletop-mobile-transfer/SKILL.md) | 组合 G1 RGB-D 台面观测、LiDAR 净空、空载与解耦平衡步态、Dex3 抓型和 RRT-Connect，执行有色圆柱与托盘转移任务。能力卡记录各阶段的验证范围。；声明输出/能力：observed_g1_source_approach、measured_joint_staged_dex3_pickup、rgbd_tactile_cylinder_lift_verification 等，详见声明 | 脚本入口候选：arm.py, execute.py；库模块：grasp_wrench.py, grip_load.py, nav.py, transfer.py | offline、replay、ros |
| [g1-visual-button-press](g1-visual-button-press/SKILL.md) | 通过 G1 29 DoF 的机载 RGB-D、局部里程计和低层关节控制，跟随黄色标识并用固定腕端按压有反馈灯的红色按钮。；声明输出/能力：基于机载黄色标识的搜索、跟随和持续停留判定、基于 RGB-D 按钮面、局部里程计和腕端运动学的静止按压、从按压期间连续绿色指示灯观测确认动作，随后撤臂和停止仿真 | 脚本入口候选：mission.py, run.sh；库模块：button_vision.py, press.py, recovery.py, wrist.py | cross_scene、physical_closed_loop、replay |

## Go2 与其他四足

| 功能包 | 实际功能与声明能力 | 执行入口与模块 | 验证信息 |
| --- | --- | --- | --- |
| [anymal-c-ros2-yellow-marker-follow](anymal-c-ros2-yellow-marker-follow/SKILL.md) | 在 ANYmal C ROS 2 仿真中，用前视 RGB、LiDAR 和局部里程计寻找并跟随黄色移动标识，确认目标停留后安全停车。 | 脚本入口候选：follow_marker.py | 详见 Skill 声明；无统一验证等级 |
| [anymal-stair-gauge-inspection](anymal-stair-gauge-inspection/SKILL.md) | "用公开 ROS 里程计、关节反馈和 RGB-D，让位置控制的 MuJoCo ANYmal C 在直线阶梯上接近有色标记、停稳并测读可见圆形仪表指针。" | 方法或说明；详见 Skill | 详见 Skill 声明；无统一验证等级 |
| [go2-edu-sdk2-visual-inspection](go2-edu-sdk2-visual-inspection/SKILL.md) | 用 Go2 EDU SDK2 仿真的公开里程计、机载点云和 JPEG 选择巡检视点并测读半圆刻度表。；声明输出/能力：go2_edu_sdk2_loopback_capture、go2_edu_sdk2_local_waypoint_tracking、go2_edu_sdk2_lidar_elevation_preview 等，详见声明 | 脚本入口候选：sdk2_cloud_map.py, sdk2_inspect.py, sdk2_read_semicircle.py | physical_closed_loop、replay |
| [go2-edu-yellow-marker-follow](go2-edu-yellow-marker-follow/SKILL.md) | 用 Go2 EDU SDK2 的机载相机、点云和运动接口跟随移动目标，按目标类型选用黄色标识或人物实现。 | 脚本入口候选：follow_go2.py, follow_target.py, prepare_person.py | 详见 Skill 声明；无统一验证等级 |
| [go2-floor-region-navigation](go2-floor-region-navigation/SKILL.md) | 用公开 Go2 机载 RGB-D 识别有色圆形地面区，组合局部路线筛查、速度步态与停稳核验。支持单目标和按调用方顺序组合多目标。；声明输出/能力：public_go2_rgbd_floor_region、go2_supported_goal_dwell_check、go2_named_effort_shutdown_audit | 脚本入口候选：run_navigation.py；库模块：floor_regions.py, go2_navigation.py, wty_policy.py | offline、replay、ros |
| [go2-ground-region-reading](go2-ground-region-reading/SKILL.md) | 从源时间配对的机载 RGB-D 提取地面数字圆区、保留可见字符证据并生成俯视读数图像。；声明输出/能力：ground_region_rgbd_detection、ground_digit_frame_selection、ground_region_top_view | 声明统一入口 entry:observe_ground_regions（call）；库模块：entry.py, floor_regions.py | replay、ros |
| [go2-onboard-gauge-inspection](go2-onboard-gauge-inspection/SKILL.md) | 通过公开 Go2 力矩接口和机载 RGB-D、LiDAR、IMU、足力完成颜色标记表盘巡检的任务级入口。；声明输出/能力：go2_source_aligned_effort_interface、go2_onboard_color_gauge_search、observed_go2_local_approach 等，详见声明 | 脚本入口候选：adaptive_inspection.py, mission.py, tiered_inspection.py, view_inspection.py；库模块：go2_io.py, navigation.py, observe.py, support_sweep.py, tiered_terrain.py, verify_report.py | offline、replay、ros |
| [go2-passive-floor-region-inspection](go2-passive-floor-region-inspection/SKILL.md) | 用控制禁用时的 Go2 前视和下视配对 RGB-D 获取地面圆区图像，校正后绑定人工读数，并通过公开反馈审计停机。；声明输出/能力：go2_passive_paired_rgbd_floor_region_evidence、go2_source_bound_visual_review、go2_disabled_effort_stop_audit | 声明统一入口 entry:run（call）；脚本入口候选：main_flow.py；库模块：entry.py | physical_closed_loop、replay |
| [go2-public-odometry-gauge-inspection](go2-public-odometry-gauge-inspection/SKILL.md) | 组合公开 Go2 里程计、RGB-D、LiDAR 和具名力矩检查，采集彩色标记压力表，再用正式帧复核 0–100 读数。；声明输出/能力：go2_partial_color_gauge_inspection、go2_public_odometry_effort_alignment、go2_same_run_scale_reading_replay 等，详见声明 | 声明统一入口 entry:run（call）；脚本入口候选：main_flow.py, run_bound.py；库模块：entry.py | physical_closed_loop、replay、ros |
| [go2-rough-effort-locomotion](go2-rough-effort-locomotion/SKILL.md) | 将 Isaac Lab Go2 粗糙地形速度策略接入公开具名力矩控制，支持已有里程计或由机载反馈估计的局部位姿，并接入观测派生的高程查询。；声明输出/能力：固定版本 Go2 粗糙地形步态推理与具名力矩适配；入口见 policy.py。、type:Go2GaitJointTargets、type:Go2EffortCommand | 声明统一入口 entry:open_targets（stream）；库模块：contact_odometry.py, entry.py, onboard_guidance.py, policy.py | replay、ros |

## 通用感知、建图与规划

| 功能包 | 实际功能与声明能力 | 执行入口与模块 | 验证信息 |
| --- | --- | --- | --- |
| [aloha-rgbd-tabletop](aloha-rgbd-tabletop/SKILL.md) | 用 ALOHA 2 MuJoCo 的公开 ROS 2 相机、TF 和关节反馈定位平放的矩形物体，用公开机器人模型生成和跟踪双臂关节目标，并从公开 RGB-D 定位矩形开口盒和回放核验入盒结果。；声明输出/能力：aloha_source_paired_rgbd、aloha_mount_rectangular_tabletop_localization、aloha_model_ik_joint_tracking 等，详见声明 | 库模块：aloha_ros.py, containers.py, kinematics.py, tabletop.py | replay、ros |
| [analog-gauge-reading](analog-gauge-reading/SKILL.md) | 在任何机器人提供的公开图像中，利用可见指针支点和相邻标定刻度测读圆形机械表盘。适用于有刻度标签或公开标定的巡检与离线采证复核。 | 脚本入口候选：read_gauge.py, read_visible_dial.py, rectify_public_capture.py | 详见 Skill 声明；无统一验证等级 |
| [cap-adapter-elevation-map](cap-adapter-elevation-map/SKILL.md) | FastDEM v0.3.1，已对齐米制点云序列到局部高程与占据栅格；保留未知。；声明输出/能力：FastDEM v0.3.1，已对齐米制点云序列到局部高程与占据栅格；保留未知。、type:Go2LocalElevationMap、type:LocalMap | 声明统一入口 entry:build_map（call）；脚本入口候选：prepare.sh；库模块：entry.py | ros |
| [cap-adapter-lidar-odometry](cap-adapter-lidar-odometry/SKILL.md) | KISS-ICP 1.3.0，瞬时 XYZ 帧到局部位姿估计，退化与 epoch 变化显式返回。；声明输出/能力：KISS-ICP 1.3.0，瞬时 XYZ 帧到局部位姿估计，退化与 epoch 变化显式返回。、type:PoseEstimate | 声明统一入口 entry:estimate（call）；库模块：entry.py | ros |
| [cap-adapter-terrain-planning](cap-adapter-terrain-planning/SKILL.md) | OMPL 2.0.1 SE(2) 几何路线；使用既有定向足迹和地形判据，不提供动态控制。；声明输出/能力：OMPL 2.0.1 SE(2) 几何路线；使用既有定向足迹和地形判据，不提供动态控制。、type:PlanarPath | 声明统一入口 entry:plan（call）；库模块：entry.py | ros |
| [lidar-scan-odometry](lidar-scan-odometry/SKILL.md) | 从带源时戳的瞬时三维点云估计局部里程计，检测平移几何退化和观测间断。用于有标定外参的 LiDAR 或离线深度点云。；声明输出/能力：instantaneous_xyz_scan_odometry、translation_degeneracy_screen、scan_odom_epoch_signal | 库模块：go2_pointcloud.py, lidar_scan_odometry.py | offline、replay |
| [observed-elevation-mapping](observed-elevation-mapping/SKILL.md) | 使用 FastDEM 将已对齐的三维观测融合为带地形特征的局部高程栅格。用于点云回放、感知建图及几何规划接入。；声明输出/能力：observed_xyz_elevation_grid、observed_grid_high_low_layers、terrain_slope_step_features | 方法或说明；详见 Skill | offline、replay |
| [qr-inspection-evidence](qr-inspection-evidence/SKILL.md) | 从公开机载图像读取完整二维码载荷，记录原图 SHA-256、像素角点与原始载荷字节，支持巡检结果复核。；声明输出/能力：onboard_qr_payload_with_source_image_hash | 脚本入口候选：read_qr.py | offline、replay |
| [terrain-footprint-planning](terrain-footprint-planning/SKILL.md) | 在已观测高程栅格上用 OMPL 规划平面位姿路线，检查定向足迹、局部高差和沿路径扫掠。可独立用于观察视点接近或局部绕行。；声明输出/能力：se2_observed_support_route、oriented_footprint_sweep_check、exact_route_goal_validation | 库模块：terrain_footprint_planning.py | offline、replay |

