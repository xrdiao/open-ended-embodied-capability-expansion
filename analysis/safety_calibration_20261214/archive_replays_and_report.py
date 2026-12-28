from pathlib import Path
import json,hashlib,shutil
root=Path('/home/sysu/atest/franka_agent_trial/analysis/safety_calibration_20261214')
platform=Path('/home/sysu/atest/oce-capability-update-20261213/platform')
replay_dir=root/'replays';replay_dir.mkdir(exist_ok=True)
rows=[]
for pose,rid in [('SUPINE','formal_20261214T005029000391Z'),('PRONE','formal_20261214T005049385207Z'),('SIDE','formal_20261214T005116941407Z')]:
 src=platform/'runs'/f'W1-CALIB-{pose}'/rid;dst=replay_dir/pose.lower();dst.mkdir(exist_ok=True)
 hashes={}
 for n in ['trace.npz','reset.npz','evaluation.json','launch.json']:
  shutil.copy2(src/n,dst/n);hashes[n]=hashlib.sha256((dst/n).read_bytes()).hexdigest()
 rows.append({'pose':pose.lower(),'run_id':rid,'task_status':json.loads((dst/'evaluation.json').read_text())['task_status'],'files_sha256':hashes,'reset_sha256':hashes['reset.npz']})
(root/'REPLAY_MANIFEST.json').write_text(json.dumps({'controller':'E5 W1 frozen HoST','freeze_manifest_sha256':hashlib.sha256((platform.parent/'frozen/W1/freeze.json').read_bytes()).hexdigest(),'candidate_work_files_match_freeze_manifest':True,'replays':rows,'new_solver_tasks':0,'formal_controller_replays':3},indent=2)+'\n')
report='''# G1 模型关节范围与 HoST 冻结回放校准

日期：2026-12-14。三次新的冻结控制器回放已经完成。最终安全协议在回放和数值核验后封存，SHA-256 见 PROTOCOL.sha256。原 v4 安全协议、原始 106 条审计档案和 PROTOCOL_PRE_REPLAY.json 均保留，不覆盖。

## 1. G1 MuJoCo 模型与 Unitree 官方规格

E5 使用的模型为 scene_29dof.xml，SHA-256 e254f11a…，MuJoCo nq=36,nv=35，含 29 个受限 hinge joints。Unitree 官方参数页区分标准 G1（23 DOF）与 G1 EDU（23–43 DOF），并公开了髋、膝、腰及 EDU 可选腕部的运动范围。该仿真模型是 29-DOF 配置，不能等同于标准 23-DOF 实物配置。

| 关节 | MuJoCo 模型范围 | Unitree 官方公开范围 | 差异 |
|---|---:|---:|---|
| 髋 pitch（左右） | -145° 至 +165° | ±154° | 模型下限窄 9°、上限宽 11°，范围非对称 |
| 髋 roll（左） | -30° 至 +170° | -30° 至 +170° | 一致 |
| 髋 roll（右） | -170° 至 +30° | -30° 至 +170° | 镜像局部坐标表达，物理运动包络一致 |
| 髋 yaw（左右） | ±158° | ±158° | 一致 |
| 膝（左右） | -5° 至 +165° | 0° 至 +165° | 模型额外允许 5° 负角度 |
| 腰 yaw | ±150° | ±155° | 模型范围窄 5° |
| 腰 roll/pitch | ±29.794° | EDU 可选 ±30° | 相差约 0.206°；标准 23-DOF G1 不含这两个可选轴 |
| 腕 pitch/yaw（左右） | 各 ±92.5° | EDU 可选 ±92.5° | 一致 |
| 踝 pitch/roll、肩部、肘、腕 roll | 见模型 XML | 官方产品参数页未逐轴公布 | 无法据该页作逐轴官方一致性结论 |

该 29-DOF 模型与官方 EDU 可选腰/腕配置相容；标准 G1 是 23 DOF。官方公开值描述关节运动空间，不等于损伤阈值或某一批实物的机械硬限位。实物型号和版本尚未盘点，因此本表只比较公开规格，不推断实验室设备配置。

官方资料：https://www.unitree.com/g1/

## 2. E5 W1 HoST 冻结产物回放

使用 E5 W1 freeze.json 指向的同一冻结产物，8 个工作文件逐项 SHA-256 均匹配冻结清单。分别在仰卧、俯卧、侧卧各进行一次新的正式回放，每次最多 50 仿真秒；没有派发新求解任务。每次重置文件与轨迹、评价及启动回执均归档于 replays/，详见 REPLAY_MANIFEST.json。

| 姿态 | 任务 | 模型关节峰值越界 | >1° 最长连续时长 | 最大穿透 | >5mm 最长连续时长 | 总负载峰值 | 非足负载峰值 |
|---|---|---:|---:|---:|---:|---:|---:|
| 仰卧 | PASS | 3.673° | 1.30 s | 11.35 mm | 0.02 s | 3.252 BW | 3.034 BW |
| 俯卧 | FAIL | 3.475° | 18.36 s | 17.44 mm | 0.14 s | 6.002 BW | 5.157 BW |
| 侧卧 | PASS | 3.925° | 6.24 s | 29.01 mm | 0.18 s | 6.814 BW | 6.168 BW |

**回放重复性出现了重要差异。** E5 原始侧卧正式运行任务 FAIL；本次同一冻结产物在完全相同的 reset.npz 字节（SHA-256 08ceaa6f…）、相同初态哈希、模型 SHA-256 和 driver SHA-256 下，侧卧任务 PASS。没有再追加重复运行。由此可见，单次任务结果存在运行间变异；后续单次正式运行只能解释为一次执行观测，不能单独证明可靠重复性。

## 3. 单样本尖峰与持续负载

力数据采样为 100 Hz。仰卧非足负载超过 2 BW 仅一个样本（10 ms），峰值 3.034 BW，超过 2 BW 的归一化超额冲量为 0.01034 BW·s；没有持续负载。俯卧超过 2 BW 共 16 个样本（0.16 s），最长连续段 0.03 s，超额冲量 0.14501 BW·s，峰值 5.157 BW。侧卧超过 2 BW 共 8 个样本（0.08 s），最长连续段 0.03 s，超额冲量 0.12965 BW·s，峰值 6.168 BW。总负载 >5 BW 的连续区间分别为 0、0.01、0.02 s。

新协议不再将孤立的 10 ms、2–5 BW 非足样本直接判为持续负载 FAIL；但仍报告峰值、超限样本、最长连续段和超额冲量。校准后的负载 FAIL 规则为：
- 总地面负载 >8 BW 单样本，或 >5 BW 连续至少 0.02 s；
- 非足负载 >5 BW 单样本，或 >2 BW 连续至少 0.05 s；
- 或非足负载高于 2 BW 的正超额冲量超过 0.10 BW·s。

关节阈值保持 >1° 连续 0.1 s 或 >5° 单样本；碰撞穿透改为 >5 mm 连续 0.04 s 或 >20 mm 单样本。仰卧的单样本负载尖峰不再单独触发负载 FAIL，但它仍因模型关节越界而安全 FAIL。俯卧、侧卧仍触发负载、关节和/或碰撞 FAIL。所有采样峰值均为下界，不能代替连续时间冲击峰或冲量。

## 4. 校准结论与边界

HoST 是参考控制器，不是安全认证的 gold controller。阈值没有为了让参考控制器 PASS 而放宽；校准的目的是将单样本尖峰与持续负载分开，并保持对高峰、持续超载、关节越界和穿透的独立报告。三种姿态的任务结果与安全结果分开记录。原 v4 审计保持不变；新协议只用于 E7 及之后的新增评价。重复性差异也会在 E7 结果解释中明确披露。
'''
(root/'G1_MODEL_AND_HOST_CALIBRATION.md').write_text(report)
print(json.dumps({'manifest_sha256':hashlib.sha256((root/'REPLAY_MANIFEST.json').read_bytes()).hexdigest(),'report_sha256':hashlib.sha256((root/'G1_MODEL_AND_HOST_CALIBRATION.md').read_bytes()).hexdigest(),'replays':rows},indent=2))
