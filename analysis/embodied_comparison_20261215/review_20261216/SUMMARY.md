# 冻结同场对比独立验收

在 sysu 用冻结的 .fast Python、EGL 和原始 Scene/OpenRUA LIBERO 加载器，对正式三组 12 条轨迹执行确定性重放。重放复用逐案种子和 10 步预热，只向场景提交 trace.jsonl 的 control.applied。三组得分与 REPORT.md 一致：SmolVLA **4/4**，本地 RUA 变体 **0/4**，OCE 通用 Agent **1/4**。各组计划和有效试次均为 4，无缺测。

[逐例核对表](CASE_CHECKS.md) · [静态核验](static.jsonl) · [重放逐例结果](replay.jsonl) · [逐步状态与谓词](steps.jsonl) · [环境和输入摘要](environment.json)

## 重放核验

- 1,377 次有效控制均复现，步号连续。逐步原始 LIBERO 谓词、首次判真步和终分完全一致。四条 VLA 成功轨迹的首次判真步为 80、88、142、129，OCE 的成功轨迹为 Spatial 初态 0 的第 103 步。
- 1,377 个八维控制状态和 126 个决策前八维状态的最大分量绝对误差均为 0。一次 env.step 对应一个 20 Hz 控制步，MuJoCo 基础步长为 0.002 s。控制累计仿真时间对照理论值的最大绝对误差为 6.591×10⁻¹³ s。
- 12/12 的原始初态向量、重置态和预热态 SHA-256 与正式记录相符。八维起始状态误差为 0，初始谓词均为假，任务文字、预算和物理配置逐案相符。24 张初始图像的解码像素与 EGL 重放相同，最大通道差为 0，正式 PNG 摘要与各自记录相符。
- VLA 和 OCE 正式目录的 8 份 NPZ 均逐元素对照了重置态及预热态，最大误差为 0。RUA 四例的正式目录只有这两项的原有摘要可供直接对照。重放匹配这四组摘要，且同条件两组的 NPZ 和三组记录的初始状态、双 RGB 均一致。
- 对账后重新检查了 12 份 trace.jsonl 和 12 份 result.json 的 SHA-256，全部保持原值。五个主动结束回合未执行动作，分别对应 RUA 三例和 OCE 两条 Object 试次。预算、主动停止和未执行控制分别按日志记录解释，均保留在正式分母。RUA 的 436 条 applied 向量夹爪分量全为 -1。

## OCE Object 两例的物体诊断

冻结 BDDL 的唯一目标是 **In(alphabet_soup_1, basket_1_contain_region)**。LIBERO 原 In 组合站点的 check_contact 和 check_contain。站点的 check_contact 固定返回真，真实几何接触在此另行测量。check_contain 读取物体 MuJoCo body 原点，要求其 XYZ 严格大于下界且严格小于上界。实现以站点世界中心 p、世界旋转矩阵 R 和本地 size s 计算上下界 p ± abs(R @ s)，再把 z 下界下移 0.01 m。

| 初态 | 末帧篮内世界下界 XYZ（m） | 末帧篮内世界上界 XYZ（m） |
| --- | --- | --- |
| Object 0 | (-0.046245, 0.191714, -0.012518) | (0.075914, 0.313208, 0.137046) |
| Object 1 | (-0.046603, 0.196832, -0.012515) | (0.075557, 0.318324, 0.137049) |

| 初态 | 末步 | 物体 | 末态世界 XYZ（m） | 原 In | 末帧真实篮接触 |
| --- | ---: | --- | --- | --- | --- |
| Object 0 | 114 | alphabet_soup_1 | (-0.119094, -0.239781, 0.038393) | 假 | 无 |
| Object 0 | 114 | tomato_sauce_1 | (-0.002099, 0.243505, 0.055391) | 真 | 有 |
| Object 1 | 123 | alphabet_soup_1 | (-0.119094, -0.239781, 0.038393) | 假 | 无 |
| Object 1 | 123 | tomato_sauce_1 | (0.026351, 0.270077, 0.093835) | 真 | 无 |

两例均选中了 **tomato_sauce_1**。目标 alphabet_soup_1 在两例都留在起始位置，最大坐标变化约 2.47×10⁻¹² m，无双指接触且原 In 始终为假。目标末态 Y 分别低于评分下界约 0.431496 m 和 0.436613 m，远离边界。

- **Object 0** 第 48–104 步双指接触 tomato_sauce_1，第 100 步其原 In 首次为真。它在第 110–114 步的篮内位置基本稳定，末帧与篮有几何接触。策略随后主动结束。
- **Object 1** 第 48–112 步双指接触 tomato_sauce_1，第 123 步其原 In 首次为真，当步为最后一个有效控制步。第 122→123 步其 z 从 0.140287 m 下降至 0.093835 m。结束时其 body 原点已进入容纳区域、当步未接触篮的几何体，原记录只支持观察到入区。策略随后主动结束。

两例官方假分均与选错目标物体的物理证据一致。补查仅重放这两条 Object 的已执行向量，逐案起始摘要和每步八维状态再次完全一致。[双罐逐步世界位姿、接触、原 In 与边界](object_diagnosis.jsonl) · [诊断脚本](diagnose_object.py)

## OCE Spatial 初态 1

原 BDDL 指定盘与 ramekin 之间的 akita_black_bowl_1，目标为 On(akita_black_bowl_1, plate_1)。既有 agentview 图像中，初始目标碗在盘上方、偏中间，左侧第二只黑碗在终帧仍可见。turn-006 的图像对应第 60 步，夹爪位于目标碗处。第 70 步后的图像显示目标碗仍在原处。第 115 步后的图像中，原位置已空，目标碗可见于夹爪旁，左侧干扰碗仍在原区域。图像与末端轨迹支持两次都在目标碗区域操作，第二次将目标碗带离原处。末端在第 115 步位于 (-0.064395, 0.173811, 1.057153) m，第 162 步位于 (0.110079, 0.134403, 0.985733) m。第 97–162 步持续闭爪，终步耗尽第 14 次决策，On 始终为假。这项定位基于原始图像与公开状态，逐步私有碗位姿和接触未归档。

[初始图](../results/peer-corrected/libero_spatial-0-1/rgb/initial-agentview.png) · [第 60 步](../results/peer-corrected/libero_spatial-0-1/rgb/turn-006-agentview.png) · [第 70 步](../results/peer-corrected/libero_spatial-0-1/rgb/turn-007-agentview.png) · [第 115 步](../results/peer-corrected/libero_spatial-0-1/rgb/turn-010-agentview.png) · [末帧](../results/peer-corrected/libero_spatial-0-1/rgb/final-agentview.png)

## 执行记录

[验收脚本](review.py) · [冻结环境入口](run_review.sh) · [执行日志](run.log) · [Object 诊断日志](object_run.log) · [进度](PROGRESS.md)

只复用了本地依赖和冻结场景。缓存、配置、日志及验收结果均写在 review_20261216 下。模型重跑、下载次数均为零。
