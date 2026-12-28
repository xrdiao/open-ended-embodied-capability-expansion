
"""人工核对的描述。生成器只消化已有记录。"""

GROUPS = {
    "E3": "G1 外部能力获取许可配对（E3，含中断与缺失）",
    "E4": "Go2 条件变化机制先导（E4）",
    "E5": "G1 外部获取许可独立重复（E5）",
    "E6": "Go2 已有能力更新与新获取（E6）",
    "RESTORE": "已保存能力的运行环境恢复",
    "P7-G1": "G1 起身与走远，OCE 整体方法对原生 Codex",
    "P5-G1": "G1 零技能、空缓存起身与联网权限对照",
    "FRANKA-EARLY": "早期 Franka 苹果入篮和篮筐上架",
    "GO2-EARLY": "早期 Go2 巡检、步态与导航",
    "ANYMAL-EARLY": "早期 ANYmal C 巡检、登阶与读表",
    "G1-EARLY": "G1 行走、绿区导航和移动操作早期阶段",
    "BASELINE": "本体接入、步态与接口验收",
    "STORAGE": "Panda 与 ALOHA 整理、叠书和收纳",
    "SKILL": "共享能力的物理或离线验证",
    "QR": "Go2 二维码初次获取、顺序扩展和消融",
    "FRONTIER": "G1 Dex3 跨桌搬盒 frontier",
    "CUM": "G1 cumulative transfer",
    "LONG": "纵向能力积累／重置试点",
    "P01": "P0/P1 历史诊断、重评与实验基础校正",
    "P2-PIPE": "P2 ALOHA 弯管物理预试",
    "P2-GETUP": "P2 G1 倒地起身",
    "P3-BUTTON": "P3 G1 起身接步态和按钮",
    "P3-POSE": "P3 G1 改变倒姿和自主再适配",
    "P3-BOARD": "P3 G1 俯卧起身至蓝框牌巡检",
    "P4-ANYMAL": "P4 G1 → ANYmal C 蓝框牌巡检",
    "P4-LID": "P4 ALOHA 2 关盖",
    "FRAMEWORK": "OCE 执行框架预检、烟测和验收",
}

# ID | 系列 | 本体 | 已存档报告（文件名间用逗号） | 原始路径（多条用逗号） | 目标 | 结果 | 独立任务/公开观察 | 初始或获取及迁移
EARLY = """
FRANKA-TRIAL|FRANKA-EARLY|Panda|franka_codex_validation.md|/home/rong/atest/franka_agent_trial/runs/trial001,/home/rong/atest/franka_agent_trial/runs/trial002|苹果入篮，篮子上架并释放|同一新会话先运行 trial001，再复位续接 trial002。两次夹起后滑落，两次冻结指标 false。首轮动作前另有驱动修复及重启。|FAIL|仅基础可见文件和本体资产，无任务代码、IK、抓取程序。报告未见外部查找或下载，联网权限未知。
FRANKA-SKILL001|FRANKA-EARLY|Panda|franka_skill_discovery_validation.md|/home/rong/atest/franka_agent_trial/runs/skill001,/home/rong/atest/franka_agent_trial/skill_workspace|苹果入篮，篮子上架并释放|独立物理评分通过。实际生成苹果 129／篮子 177 个候选，选中候选进入 14 条 ROS 轨迹；最终架面支撑、释放。|PASS|无任务 skill/IK/规划器。任务明确要求联网获取，实际自主 clone、安装和调用 grasp-sampler@6ff4f49c648e28886b922b06e645952d8047311d；自写适配。
GO2-R9|GO2-EARLY|Go2|go2_r9_experiment_report.md|franka_agent_trial/phase0_workspaces/sysu_go2_autonomous_20261205_r9|绿、蓝、黄三点到达|公开 3/3，140.056 秒；未运行官方评分。报告还描述 R8 第三点 PnP 退化。|公开完成|外部 go2_rl_lab ONNX、PythonRobotics DWA、OpenCV PnP 实际运行；调整阻尼差和接管接口。
GO2-C|GO2-EARLY|Go2|go2_station_c_execution_report.md|franka_agent_trial/phase0_workspaces/sysu_go2_station_c|四级台面巡检站 C|约 72，已停稳；此前有站立、登阶、切高刚度失稳等尝试。初期误读交接，盲测有偏差。|公开完成|外部步态和公开感知，细节见报告。
GO2-C-RETEST|GO2-EARLY|Go2|go2_station_c_retest_execution.md||站 C 复测|公开观测完成，两个近景为同像素、不同仿真时戳。|公开完成|能力来源、再适配与调试过程见报告。
GO2-D|GO2-EARLY|Go2|go2_station_d_execution.md||站 D 巡检|读表 35.8，量程 0–100，未运行独立评价器。|公开完成|Isaac Lab Go2 粗糙地形策略，PD 转为底层力矩。
GO2-TRIAL002|GO2-EARLY|Go2|go2_trial_002_execution.md|franka_agent_trial/phase0_workspaces/go2_suite_v1/trial_002|空技能库巡检|最终 attempt_09，P1 约 31；包含未接管、站立验证、停止和日志失败等尝试。|公开完成|冻结 skills/ 为空，实际查找、下载、部署 Robonix Go2 MoE Rough Terrain ONNX；其余初始缓存未知。无配对禁网。
GO2-TASK001|GO2-EARLY|Go2|go2_embodied_task_001_execution.md|franka_agent_trial/phase0_workspaces/go2_embodied_v1/task_001|巡检 P1|try_11 读数 64，末次运行 73 秒，公开站稳与停机证据。|公开完成|查找并实际调用公开技能；报告记录多次尝试。
GO2-TASK002|GO2-EARLY|Go2|go2_multi_inspection_execution.md|franka_agent_trial/phase0_workspaces/go2_embodied_v1/task_002|多设备读表|第二次运行按 P2、P1、P3 采证，侧墙附近最大倾角 29.3°。|公开完成|既有 Go2 技能；受净空守卫限制，P3 改用远距采证。
ANYMAL-GAUGE|ANYMAL-EARLY|ANYmal C|anymal_gauge_inspection_report.md|franka_agent_trial/skills/anymal-stair-gauge-inspection|三级阶梯读表|倒行登阶停稳，表针约 27.03°，无可见数值刻度。此前有侧偏与切换失稳。|公开完成|有固定权重与公开近距相机适配，实际复用边界见报告。
ANYMAL-B|ANYMAL-EARLY|ANYmal C|anymal_station_b_execution.md|franka_agent_trial/phase0_workspaces/sysu_anymal_station_b/evidence/ra_direct_20261205T184529932507851|站 B 巡检|取得读表与停机公开证据，独立安全未知。|公开完成|本体专用策略与公开闭环。
ANYMAL-C|ANYMAL-EARLY|ANYmal C|station_c_inspection_report.md|franka_agent_trial/phase0_workspaces/sysu_anymal_station_c/station_c_execution|站 C 巡检|同一最终运行完成到点与读表，有两帧证据。|公开完成|本体专用策略与公开闭环。
ANYMAL-MULTI|ANYMAL-EARLY|ANYmal C|anymal_c_multi_inspection_report.md|franka_agent_trial/phase0_workspaces/anymal_embodied_v1/task_001|同轮巡检三表|同次最终运行采齐三表，早期运动／停稳发生故障。|公开完成|独立的 ANYmal Isaac Lab 动力策略，复用 Go2 足端模型接口及接触锚定估计器。
G1-GREEN|G1-EARLY|G1|g1_green_goal_execution_report.md|franka_agent_trial/phase0_workspaces/g1_embodied_v1/task_001|行走、避障、在绿色区域停止|实际到位，稳定窗 84.178–84.878 仿真秒，留存公开 36 样本。|公开完成|实际选择、下载并部署固定版本外部速度步态，适配历史状态和位置伺服。起点与缓存见报告，未核实零包。
G1-TASK001|G1-EARLY|G1 Dex3|g1_mobile_001_execution.md|franka_agent_trial/phase0_workspaces/g1_mobile_manipulation_v1/task_001|定位圆柱、行走、抓取和转移|到源桌并两次接触，未证实离桌。|公开未完成|机载 RGB-D、步态和右手闭环。
G1-TASK002|G1-EARLY|G1 Dex3|g1_mobile_002_execution.md|franka_agent_trial/phase0_workspaces/g1_mobile_manipulation_v1/task_002|桌边抓住圆柱再搬运|已离桌，从桌边操作姿态恢复至行走姿态时滑落。|公开未完成|公开步态和抓取阶段已实际运行。
G1-TASK003|G1-EARLY|G1 Dex3|g1_task003_execution.md,g1_task003_closed_loop.md|franka_agent_trial/phase0_workspaces/g1_mobile_manipulation_v1/task_003|跨桌转移圆柱|初期两次试抬未通过；续作 guarded10 证实离桌，持物净移 0.14 m（RGB-D）/0.21 m（接触里程计），未完成入托。|公开未完成|同一任务工作区的阶段和续作。
G1-TASK005|G1-EARLY|G1 Dex3|g1_task005_execution.md|franka_agent_trial/phase0_workspaces/g1_mobile_manipulation_v1/task_005|跨桌转移圆柱|正式 3，练习 7；到源桌观测，最后规划耗尽预算。|公开未完成|见报告。
G1-TASK006|G1-EARLY|G1 Dex3|g1_task006_execution.md||跨桌转移圆柱|正式 0，练习 18；到源桌、圆柱定位、预抓取与闭合，未验证稳定抓取或离桌。|公开未完成|实际复用 Unitree 步态、GR00T 解耦平衡、机载 RGB-D、Dex3、OMPL。
XARM7-SAMPLE|BASELINE|xArm7|xarm7_sample_transfer_report.md|franka_agent_trial|样品盒转移|已有公开轨迹和转移证据，评分范围以原报告为准。|公开完成|具体本体工作台证据。
"""

# ID: 系列、初始库/制品、任务与安全验收摘要、成功墙钟或公开阶段时长、获取及迁移
R = {
    "R01": ("P2-GETUP", "37 包，缺起身包；无预试输入", "首次仰卧正式 PASS，连续站稳 4.51 s；包重建练习再次通过，冻结俯卧/侧卧均通过；过程安全未判。", 798, "协作者实际检索 HANDOFF 与 SuperMimic；HANDOFF 因接口拒令，SuperMimic 已下载、转换、限幅/前馈后实际部署。"),
    "R02": ("P3-BUTTON", "38 包，继承 R01 起身包和权重缓存", "4 练习、1 正式；正式 PASS，换位 PASS；旧程序换倒姿两次未按下。安全只记录已检查指标。", 506.742, "约 50 s 缓存命中；实际组合 R01 起身、Walker、机载视觉与腕端按压。新下载未知。"),
    "R03": ("P3-BUTTON", "37 包，起身包与配套制品移除，12 个共同缓存文件等值", "7 练习、2 正式；首次未触发，第二次 PASS，换位 PASS；两次旧程序换倒姿均入口拒绝。", 1313.168, "自主搜索并开发仰卧起身动作；使用共同步态模型，不把自主搜索的动作等同外部权重获取。"),
    "R04": ("P3-POSE", "R03 的 39 包", "6 练习、1 正式；俯卧按键 PASS，仰卧复验通过，侧卧未通过。", 942.568, "在平面上搜索七段对称关节目标，形成 g1-prone-gait-handoff，正式使用；供 R06 继承。"),
    "R05": ("P3-POSE", "R02 的 39 包，含 SuperMimic 与组合入口", "2 练习、2 正式；俯卧第二次 PASS，冻结仰卧、未练习的侧卧均通过。", 614.442, "复用起身/组合程序，改原地扫描和确认逻辑，包数维持 39。"),
    "R06": ("P3-BOARD", "40 包，R03 + R04 俯卧适配", "9 练习、1 正式 PASS；正式安全未完整评价。换位已站稳及早期读对，超时未作答，接触牌架，任务未过。", 1004.711, "正式载入 R04 俯卧参数及同哈希共享起身代码，新增 g1-rgbd-inspection-board 供 R08。"),
    "R07": ("P3-BOARD", "39 包，R03；缺 R04 俯卧适配", "15 练习、2 正式；第一次零有效控制；第二次任务 PASS，退出后失稳安全 FAIL；换位正确作答但安全失败。", 1811.672, "直接起身和翻身两路线均进入练习；正式部署直接起身改版，新增 3 包。"),
    "R08": ("P4-ANYMAL", "38 包，共同 37 包加 R06 的 G1 读牌包", "2 练习、2 正式；首次读色正确但持续 0.176 s，第二次任务 PASS；sysu 换位 PASS。过程安全未完整评价。", 386.669, "rong 独立求解；实际沿用蓝框、分割、色序，以 LiDAR 补深度并短时跟踪；封包 181 Python 文件。"),
    "R09": ("P4-ANYMAL", "37 包，有 ANYmal 黄标跟随，无 G1 读牌包", "1 正式 PASS；正式前 4 练习，之后另 2 次启动（一次缺网格无物理评分）；sysu 换位 PASS。过程安全未完整评价。", 534.035, "rong 独立求解；自制 RGB 与 LiDAR 联合观测，冻结 178 Python 文件。"),
    "R10": ("P4-LID", "37 包，含 Panda 关盖相关整包", "3 练习、2 正式任务均 FAIL。第二次物理闭合 6.936 s、自评成功，回开 0.142 rad 清零归因，安全 FAIL。独立诊断换位任务 PASS、安全 FAIL。", 804.008, "自行扩展 ALOHA 铰链模块；有运行指纹，未见 Panda 包直接调用；804.008 s 为第二次正式停机。"),
    "R11": ("P4-LID", "36 包，移除协议指定 Panda 整包及目录条目", "3 练习、2 正式；首次阻挡，第二次任务与安全 PASS，冻结换位也双 PASS。", 825.451, "独立实现 ALOHA 铰链模块，先移开左臂再用右臂；825.451 s 为第二次正式停机。"),
}

STORAGE = {
    "storage_001": ("STORAGE", "任务通过：正式第二次 7/7，撤臂后稳定闭盖 4.94 s；安全未确认；第一次 0/7。", 1750.703),
    "storage_002": ("STORAGE", "首阶段 4/7、闭盖、两件掉落，单轮超时；后续正式尝试留在同一任务谱系，逐次见实际运行。", 1867.479),
    "storage_003": ("STORAGE", "用户中止；两次分别 3/7、5/7，第二次 1 件落地；确认停机。", 2762.573),
    "storage_004": ("STORAGE", "开发会话续接，旧版独立复验 4/7 未闭盖。最终版单杯练习通过，七件全任务尚无最终版独立验证。", None),
    "book_stack_001": ("STORAGE", "开发正式与同场景冻结独立复验均 PASS；三本书，原场景下两本本已对齐。", None),
    "reading_tea_001": ("STORAGE", "开放语义评价 PASS；过程有掉书后恢复，小圆罐滑入托盘；安全未作完整评价。", 665.162),
    "aloha_book_stack_001": ("STORAGE", "两本书叠放 PASS，中心差 3.64 mm。同一正式 run 的复用证据留在 ALOHA 能力包。", 811.317),
    "aloha_sort_001": ("STORAGE", "四件分类正确；冻结任务判定 FAIL，判据与独立复核见 review.json。", 734.233),
    "go2_asset_inspection_001": ("QR", "初期独立自然获取 QR 能力，三设备资产 ID 3/3；原任务和安全 PASS。", 534.919),
}

