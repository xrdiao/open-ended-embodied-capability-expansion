---
name: go2-edu-yellow-marker-follow
description: 用 Go2 EDU SDK2 的机载相机、点云和运动接口跟随移动目标，按目标类型选用黄色标识或人物实现。
---

# Go2 EDU 目标跟随

沿用能力条目标识 `go2-edu-yellow-marker-follow`。按公开任务中的目标类型选入口。

## 黄色标识

适用于 `go2_edu_sdk_core_v1` 仿真中能由前视相机辨认的饱和黄色标识。使用工作区内的公开 Go2 模型与 SDK2，依赖 NumPy、SciPy、Pillow 和共享技能 `go2-edu-sdk2-visual-inspection` 中的 `sdk2_inspect.Robot`。运行期间保持唯一运动控制者。

在任务工作区用公开启动脚本开启仿真，从回执取得 Domain ID 后运行。证据目录需使用新的运行子目录。

```bash
source ./env.sh
export PYTHONPATH="$PWD/skills/go2-edu-sdk2-visual-inspection${PYTHONPATH:+:$PYTHONPATH}"
python -B skills/go2-edu-yellow-marker-follow/follow_target.py "$DOMAIN" "$EVIDENCE_DIR"
```

- JPEG 转 HSV 后按色相、饱和度和亮度提取连通区域，用面积及与最近观测的位置差选中候选。目标暂时出框时停车并向最后观测方向转动搜索。
- 依据公开模型的相机视角、俯仰和 LiDAR 安装偏移，将点云投影到选中区域，用相近的多个回波估计从机身原点到目标表面的水平距离。短暂缺少匹配回波时可用最近的点云距离和标识像素高度估计距离。
- 以图像方向误差和距离误差生成机体系速度。前向走廊受近障限制时尝试短距离侧向移动。点云过期时停止发送运动速度。
- 终点依据估计目标位置、实测机体速度和连续近距观测推断。默认观察目标持续静止 18 秒。可按任务的临时停留时长调整 `--hold`，并按运行预算设置 `--seconds`。
- `track.jsonl` 记录本地估计位置、点云测距、控制命令、目标位移与停车结果。保留初次发现和最终的机载 JPEG。正常结束后用工作区公开接口关闭仿真。

相机、点云坐标和外参来自工作区 `INTERFACE.md`、`robot/go2.xml` 和 SDK2 类型定义。迁移本体时检查外参、点云字段和运动速度响应。同色物体、长期遮挡和复杂绕障需要额外的目标关联或路径规划。

## 验证

在公开动态练习中验证近距离激活、转弯、短暂停留后恢复跟随和停车。正式仿真验证了视野外的目标搜索、行进中的停顿与重新跟随，以及停留确认后停车。两次完成验证的终点观测距离均约 1.0 米，SDK 均返回停车成功。

## 人物

适用于 Go2 EDU SDK2 闭环仿真中的单人跟随。入口 `follow_go2.py` 通过公开前视 JPEG、机载 LiDAR 和机体相对状态估计目标，并通过高层运动接口保持约两米距离。它处理短时失去视线与开放空间中可绕过的实体障碍。多人身份关联、持续不可见、无可通行绕行路径和实机均未验证。

在带公开 Go2 模型、SDK2、NumPy、Pillow 和 Cyclone DDS 的任务环境中物化入口与保留制品。

```bash
python3 skills/go2-edu-yellow-marker-follow/prepare_person.py work/go2-follow
```

执行器从任务根目录启动，并提供 `GO2_SDK_DOMAIN_ID`、公开 SDK 的 `PYTHONPATH` 和环回 DDS。正式调用参数为 `["work/go2-follow/follow_go2.py", "--seconds", "54"]`。入口从保留的 wheel 临时展开 CPU ONNX Runtime 和其依赖，运行时使用本地模型。程序向标准输出写逐行 JSON，退出时调用 `StopMove`。模型来源、依赖版本和校验值见 `ARTIFACTS.json`，二进制保存在共享 `artifact_store/sha256/`。

E4 在两条开放绕行路线分别验证了冻结入口的正式运行与独立新会话复用。两次行进距离覆盖率均为 100%，终点均满足 2.40 米内连续 2.50 仿真秒。两条路线均观察到实体几何全遮挡后重新可见，评分使用独立物理轨迹。人物控制器源码与 E4 R 冻结产物逐字节相同，保留了黄色标识的独立检测器及原调用契约。
