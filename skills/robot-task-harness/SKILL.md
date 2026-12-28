---
name: robot-task-harness
description: 可选任务状态、决策和恢复记录，支持基于真实公开观测核验效果。
---

# Robot Task Harness

TaskHarness 是可选 Python 工具，不是任务执行前置条件。可直接使用机器人公开接口、已有能力或其他程序。

TaskHarness 可将任务目标、决策、调用结果、证据与能力缺口记录于当前工作区 evidence/。通过 attach(ctx)、register、call、packet、remember、gap、reconcile 等接口复用上下文及记录，具体参数见 task_harness.py。request_capability 可搜索共享能力库。drive 接收实际宿主回调；没有回调时不会自行启动或唤醒 Agent。

真实观测需注明源时间及有效上下文，失效事实不能继续作为当前状态。stop_session 与 finish_task 分别表达停止与任务效果，不能用普通返回值替代真实结果。控制方式及任务成功判断由执行 Agent 结合实际接口决定；不存在能力准入或任务流程约束。
