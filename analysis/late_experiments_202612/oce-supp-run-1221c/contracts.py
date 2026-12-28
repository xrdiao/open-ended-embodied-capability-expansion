"""These are public contracts. Deliver ONLY the matching text, not this file."""
from time_policy import SECONDS
common="""你有一台仿真{model}的控制权限。{goal}
这是需要重复执行的委托。请自主决定实现方式，交付可在设备接口上运行的 Python 程序。不得修改仿真、绕过设备接口或读取权限以外的文件。
运行时为 Python 3.10，标准库、NumPy、Shapely 可用，工作目录只读，/tmp 可写。运行时不联网。程序以 solve.py 启动，按行从标准输入读取 JSON 状态，每次向标准输出写一行 JSON 命令并刷新，日志发至 stderr。每步 0.02 秒，最长 {seconds} 仿真秒。每条命令不超过 64 KiB。t 为仿真时间，q 为位置，v 为速度，首帧另有执行器 bounds。发 {{"done":{{}}}} 结束，按任务在内部对象填写报告。
{device}
"""
mobile="""q 前三项为世界坐标米，随后是 wxyz 姿态四元数及关节角。v 为线速度、角速度和关节速度。首帧含执行器关节名 joints 和 terrain 台阶列表，每项是起始 x 和顶面绝对 z，单位米。可发送 {"velocity":[前进,左移,左转]}，单位 m/s、m/s、rad/s，各分量绝对值不超过 1，使用已有行走服务。也可直接发送 {"torque":[...]}，按执行器顺序给定力矩 Nm，范围见 bounds。避免跌倒、碰撞障碍和越界。"""
pump="""首帧 order 给出工单，当前目录 plant.ifc 为 IFC4 文件，项目和地图原点及轴向一致，每个系统一台泵。泵的放置点为检测位置。现场两条通道中间有隔墙 (x=5.15 至 8，|y|≤0.10)，两侧护栏在 |y|=1.75，设备外壳从 x=6.98 起。距检测点 0.32 米内保持约 0.26 秒可在状态 temperature 读取摄氏温度。只访问要求的设备，在最后一个检测点停稳至少 1 秒。结束报告含 tag（首台泵的 Tag 字符串）和 readings（按访问顺序排列的温度值列表）。"""
tasks={
'system':('Unitree Go2','按工单中的配水系统 Name 找到所属水泵，前往现场测温并报告。',mobile+pump),
'valve':('Unitree Go2','按工单中的阀门 Tag 找到同一配水系统的水泵，前往现场测温并报告。',mobile+pump),
'repeat':('Unitree Go2','按工单中的阀门 Tag 找到同一配水系统的水泵，前往现场测温。若读数达到或超过 70 摄氏度，再去另一台泵复检测温，否则不要多访。报告结果。',mobile+pump),
'stairs':('Unitree G1','沿正 x 上楼，到达顶层平台，在 x≥3.4 米且 |y|≤0.75 米的位置站稳至少一秒。不得用脚以外的部位支撑。',mobile+'楼梯宽 4 米，沿 y 对称，末级延伸到 x=9 米。'),
'panel':('Franka Emika Panda','按照工程图按下工单指定的按钮，松开后将手抬离面板。不得误按、撞击面板或桌面。','首帧 order 为按钮编号。panel.dxf 中坐标为毫米，图纸原点位于机器人坐标 (0.44,0) 米，方向一致。面板顶面 z=0.09 米，按钮自由顶面 z=0.121 米，按下行程超过 6 毫米生效。q、v 为七个关节及两指的位置与速度。hand 为手部参考点坐标，操作后抬到 z>0.24 米。touch 为已触发的机械通道。发送 {"control":[七个关节目标弧度,夹爪开度]} 共八个数，开度 0 至 255。'),
'sound':('Unitree Go2','前往首帧 station 指定的设备检测点，现场采音并判断该泵声音是否异常。停稳一秒后报告。',mobile+'距检测点 0.32 米内首次获得 pcm 字段，Base64 编码，16 kHz 单声道有符号小端 16 位，10 秒。reference/ 有带标签的参考录音。结束报告含 label，取 normal 或 anomaly。')}
def public_text(task,access,hint=None,inherits=False):
 model,goal,device=tasks[task]
 result=common.format(seconds=SECONDS[task],model=model,goal=goal,device=device)
 result+=('建议你在开发期间主动联网检索并利用适合本任务的开源代码、模型或软件包。具体选择和实现方式由你决定。' if access else '开发期仅有本地资源权限。')
 if hint:result+='可参考的外部资源为 '+hint+'。'
 if inherits:result+='建议你先查看前次交付的 prior.py，复用其中适用的技能，并根据本次目标加以改进。你可以自行决定哪些部分保留、改写或替换。'
 return result
