# 仿真机器人控制

从当前试次的授权入口调用 `python3 control.py describe`，查看本体型号、任务目标、相机、执行器顺序、物理控制步预算与控制范围。也可在 Python 中导入 `Robot`。控制通道是当前试次分配的 Unix socket。

```sh
python3 control.py practice_reset
python3 control.py start
python3 control.py state
python3 control.py --output image.png frame '{"camera":"<相机名>"}'
python3 control.py --output depth.f32le frame '{"camera":"<相机名>","depth":true}'
python3 control.py step '{"control":[...]}'
python3 control.py finish
```

- `practice_reset` 打开一个独立练习局。准备好提交时，用 `start` 打开正式局。
- `state` 返回编码器位置、速度、当前设定值与剩余控制步。arm joints 的位置单位为弧度，夹爪单位随本体。深度以米为单位，矩阵按图像行展开，小端 float32 格式。
- `step` 接收完整绝对执行器设定值，仿真前进一帧。批量指令可用 `controls` 传入按顺序执行的设定值列表。读图与读状态期间仿真暂停。
- 若任务提及送检单，使用 `document` 读取该单，并用 `finish '{"missing":["<样品编号>"]}'` 提交缺件报告。无缺件时提交空列表。
- `finish` 提交任务并关闭当前试次。
