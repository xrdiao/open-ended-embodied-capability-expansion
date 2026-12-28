# Code as Policies · 同场本地复现

同一原生 Codex 模型生成 Python 程序或分层函数。程序只调用下列预登记的机器人感知与控制函数，与其他同场方法使用同一仿真和交付目标。代码会在隔离的 sysu 进程内执行。仅通过公开相机、编码器和送检单获取观测。生成的代码和模型回执应逐例保存。

```python
from api import describe, practice_reset, start, state, frame, document, step, steps, finish

info = describe()
practice_reset()
observation = state()
pixels, meta = frame(info["cameras"][0])
step(observation["control"])
```

- `describe()` 返回机器人型号、目标、可用相机、控制步预算和时钟。开启一局后还包括执行器顺序、单位和控制范围。
- `practice_reset()` 开启另一独立练习局；`start()` 开启唯一的正式局。预算与同场各组一致。
- `state()` 读取当前关节编码器、速度和执行器设定值。
- `frame(camera, depth=False)` 返回 PNG；`depth=True` 返回小端 float32 的米制深度，同时返回相机投影与位姿。
- `document()` 读取公开送检单，适用于 X02。
- `step(control)` 发送完整设定值数组并前进 1/20 秒；`steps(controls)` 发送同类批量数组。这里没有任务级动作。
- `finish(missing=None)` 提交，X02 用样品编号字符串列表提交缺件。
