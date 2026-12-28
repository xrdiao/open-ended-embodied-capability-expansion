# 公开交互入口交接

主控经 RD 在 sysu 的 locomotion 分配目录执行下列命令。每席使用唯一 ID。先开独立练习。由主控选择正式编号后启动新的工作区和 socket。允许继承本席练习产物时，只复制该席自己产生的 `work/` 内容。

```bash
runtime=/home/sysu/atest/franka_agent_trial/.runtime/bin/python
"$runtime" -B trial.py prepare T03 SEAT_PRACTICE
"$runtime" -B public_session.py open T03 SEAT_PRACTICE practice --method O1

"$runtime" -B trial.py prepare T03 SEAT_FORMAL
"$runtime" -B public_session.py open T03 SEAT_FORMAL 01 --method O1
```

可将任务替换为 Q03 或 H07，将方法替换为 O2 或 C1。正式编号为 `01`–`05`。入口持续至 `finish`、正式预算截止或设施中断。主控可经受控调用将公开任务 `task.json` 和当次 socket 映射到求解端。socket 位于 `public/<TASK>/<ID>/evidence/control.sock`。程序入口可另用 `trial.py run`。研究端冻结文件、私有状态和评价均在公开权限之外。

## 固定的传输格式

每条连接写入一行 UTF-8 JSON 并读取一行响应。调用者可并行连接，宿主顺序处理请求。一条连接提交一个请求。

```json
{"id":"ops","op":"describe"}
{"id":"robot-read","op":"ros.read","endpoint":"/scan"}
{"id":"go2-observe","op":"sdk.call","group":"video","method":"GetImageSample","args":[]}
{"id":"bash","op":"shell.run","command":"ros2 topic list"}
{"id":"report","op":"report.submit","report":{}}
{"id":"finish","op":"finish"}
```

响应例为 `{"id":"report","ok":true,"result":{"submitted":true}}`。关闭确认只含 `finished`。出错返回同一 `id`、`ok:false` 与错误文本。报告以各自任务的公开 `task.json` 为准。研究端评价只落私有试次目录。

`describe` 返回当次可用的 ROS、DDS 和 SDK2 操作集合。ROS 的 `read`、`publish`、`call` 按固定 topic 或 service 及消息类型访问。ROS 发布的 `message` 为原消息字段树，使用 `stamp:true` 时由传输层填写当前 ROS 消息时间戳。DDS 结构按原生字段传递，发布低层报文时在未提供 `crc` 的情况下用原版 SDK2 算法填充。SDK 客户端以 `group`、`method`、位置参数 `args` 调用。可选 `count` 和 `rate_hz` 仅控制重复发送同一个原始请求。图像和二进制字节以 base64 表示，数值数组保留原始顺序。

O1 和 O2 使用同一 Bash 实现，当前目录、环境变量和已创建文件跨工具调用保存。主控可在启动 O1 前将受控代理放入该席 `evidence/proxy.sock`。隔离回环上的 HTTP 代理转发到该 Unix socket，`HTTP_PROXY` 与 `HTTPS_PROXY` 随进程环境提供。O2 即使目录中有该 socket 也不启用代理。C1 只暴露封存的原生观测、控制和报告操作，关闭 Bash 路线。

从 sysu 研究端可用以下客户端调用。需要较长 Unix 路径时，客户端以 socket 父目录为工作目录连接。

```bash
"$runtime" -B public_session.py request 'public/T03/SEAT_PRACTICE/evidence/control.sock' '{"id":"ops","op":"describe"}'
"$runtime" -B public_session.py request 'public/T03/SEAT_PRACTICE/evidence/control.sock' '{"id":"finish","op":"finish"}'
```

## 验证记录

O1 和 O2 的独立练习中，随机探针验证了 Bash 环境变量与工作目录持久化。O1 的 loopback 到 Unix socket 路由使用合成 HTTP 服务器验证，生产代理由主控提供。O2 测试同时放置代理 socket，公开 Bash 中未启用代理。三项 C1 独立练习均验证 `shell.run` 拒绝及原生通道可调用。T03 收到 360 束扫描并得到原生驱动接收计数。Q03 收到 SDK2 JPEG，StopMove 成功，并收到 DDS LowState。H07 收到原生 320×240 RGB、成功读取 GetFsmId 和 DDS LowState。练习日志和证据标识见 `dev/dynamic-public-validation.log`，接口代码、公开操作集合和场景清单摘要见 `public-operation-seal.json`。
