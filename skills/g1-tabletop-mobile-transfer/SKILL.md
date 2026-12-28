---
name: g1-tabletop-mobile-transfer
description: 组合 G1 RGB-D 台面观测、LiDAR 净空、空载与解耦平衡步态、Dex3 抓型和 RRT-Connect，执行有色圆柱与托盘转移任务。能力卡记录各阶段的验证范围。
---

# G1 圆柱移动操作

适用接口为公开的 G1-with-Dex3、43 路原生位置命令、同步关节/IMU/双足/手部区域反馈、机载 RGB-D 与 LiDAR。输入为授权工作区中的 TASK.txt、interface.json、公开 MJCF 和当前会话观测。当前支持相互可区分的红色、蓝色目标，近竖直圆柱、水平源台面和可见托盘。源台面、接近方向、执行手、支撑站位和关节轨迹都在当前会话估计。禁止使用实例固定坐标或读入场景真值。

## 准备与运行

在授权工作区激活该工作区的公开环境。复用公共 G1 步态的 ONNX Runtime。将 OMPL 2.0.1 安装到该工作区自己的依赖目录。可在同一目录安装 Ruckig 0.12.2，用于保持已检查关节段的标量时间参数化。使用公共 g1-decoupled-position-balance 的 prepare_resources.py 校验或准备固定上游权重，默认将资源放在任务工作区 work/resources。相关资源与公共依赖的来源见各 Skill 的说明。运行前选择一个已授权的仿真连接，同时只允许一个控制调用者。

~~~
source ./env.sh
python skills/g1-decoupled-position-balance/prepare_resources.py --resources work/resources
source ./ros_env.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python skills/g1-tabletop-mobile-transfer/execute.py \
    --kind practice --label current-attempt --stage full \
    --sample-color red --tray-color blue --body-travel 1.0 --object-travel 1.2
~~~

上层按工作区约定启动或重置仿真。入口消费当前已启动且未启用控制的会话。practice 模式会用公开练习停机入口关闭本次驱动。formal 模式使用对应的公开正式停机入口。未判定完成时查看 attempt 的 action-result.json、telemetry.jsonl、stop-result.json 以及 driver-stop.json。只在当前观测确认前置条件和所需能力后开启正式 run。练习可选 navigate、grasp、pickup 或 full 以定位能力缺口。grasp 使用练习中预先安排的可达站位，并重新从机载观测寻找目标。

源台面接近阶段重用 Unitree 空载步态和 GR00T 解耦平衡。直进被阻断时由 LiDAR 栅格和 A* 产生局部绕行候选，再用当前与目标朝向的足迹检查候选扫掠。只有确认下一段净空才行进。近台导航已在有近侧障碍的 G1 ROS 练习中通过。

机械臂用当前台面和公开本体模型验证关节过渡，过渡保留实测手指姿态。抓型候选按圆柱侧面接触位置验证高于桌面的抓取带，利用预期接触高度估计食指和中指的负载比例。下探、闭合和试抬用有界腕位补偿。`grip_load.py` 单独更新拇指、食指和中指的位置目标，采用带滞回的具名触觉反馈保持预载。试抬沿用同一个持有区间，夹力不足时暂停抬升。离桌仍由源时间配对的独立 RGB-D 和连续触觉共同核验。

已在公开 G1 ROS 练习验证从机载定位到受保护下探、对向接触及三指预载。载荷转移阶段曾出现物体倾滑、对向触觉到期和试抬失败。机械臂固定基座的合成动力学仅作为诊断，整机离桌、带载步行和释放仍待验证。当前入口记录尝试阶段和停机回执，独立评价提供任务验收。托盘之后的旋转对称样品轴向自转需要额外可观测证据。

证据中的仿真闭环、离线回放与仍开放的能力缺口见 CAPABILITY.json。任务目录中的原始相机帧、规划包、遥测、练习道具和目标不属于可复用 Skill。

## 站位重选与抓型候选

接近台面时使用当前 LiDAR 净空筛选多个距离和视角的站位，保留实际朝向变化的足迹检查。在足底接触及速度稳定后切换到近台操作，当前候选受阻时重新观测并尝试另一个站位。已有正式场景的重选站位到达证据。步态在部分低速指令下实测不移动，需保留相应步态已验证的启动与转向指令范围。

抓型规划可用圆柱表面候选接触点及多组假设摩擦系数估计支持竖直载荷的余量。常规入口保留几何接触带和预载分配，力旋量评分用于排序，由实际触觉和独立 RGB-D 继续检验离桌。Ruckig 已完成轨迹插值的离线检查。可在独立练习中用 `--adaptive-grip` 评估沿拇指方向的小幅腕位补偿。该试验尚未验证真实离桌，自动执行默认采用原预载方式。

停机用源时间对齐的足力核验物理站立，原生停止回执与驱动退出各有证据。反馈时间戳不连续时记录核验失败。能力卡保留未达成阶段的失效条件。
