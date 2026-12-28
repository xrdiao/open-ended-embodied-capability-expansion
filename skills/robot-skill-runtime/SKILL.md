---
name: robot-skill-runtime
description: 可选公共能力检索、调用、执行记录、观测与控制上下文工具。
---

# Robot Skill Runtime

所有能力直接来自当前共享 skills/。可直接使用各能力的公开入口，也可按需使用本工具，不要求统一调用方法。

```bash
source ./env.sh
cap search "需要的功能"
cap describe <name>
cap plan <name>
cap call <name> --goal @work/goal.json --params @work/params.json
cap catalog
```

检索结果的 entry_status 表示是否声明统一可调用入口，不代表物理任务验证通过。未声明统一入口的能力仍可按其 SKILL.md 直接使用。验证信息是证据，不是运行许可。

Python 接口：CapabilitySession 或 RobotContext 的 call(name, goal, **params)；流式能力用 open。RobotContext 也支持 register/run、bind、watch、resource、catalog，按需复用同一公开观测和控制上下文。具体签名参见 robot_runtime/ 源码及各能力声明。使用 G1Session 前须核对当前公开接口是否提供其需要的具名关节位置和观测，不能把不同桥接协议视为等价。

可选条件监测使用实际传感时间和观测，过期信息不得用作当前状态。物理安全、停止确认与目标效果分别判断。运行时不自行选定任务方法，也不启动其他 Agent 或仿真。

工作区的 evidence/ 保存调用记录和公开证据；Python 内联源码记录仅在相应环境启用时留存到 work/executed_sources，不自动生成 Skill。正常退出或源码留存均不等于效果验证。实际可复用的实现由 Agent 维护到共享库。

RAX/ASPIRE 来源、许可证与适配说明见 vendor/provenance.json。原有控制接口的适用范围不因迁移而扩大。
