from pathlib import Path
import json
z=Path(__file__).resolve().parent
prev=z.parent/'z12_20261215'
order=['a1 b1 c1','d1 c2 b2','d2 a2 b3','a3 c3 d3','b4 c4 a4','d4 b5 a5','c5 d5']
blocks=[g.split() for g in order]
(z/'blocks.json').write_text(json.dumps(blocks))
for tags in blocks:
 for tag in tags:
  src=dict(a='n1',b='w1',c='w1',d='s1')[tag[0]]
  s=(prev/('task-'+src+'.txt')).read_text().replace('oce-z12','oce-z13').replace('device-'+src,'device-'+tag)
  s=s.replace('每次给新操作选不同的短英数字编号',f'每次给新操作选不同的短英数字编号，每个 RD 写请求的 client_request_id 均须加唯一前缀 oce13-{tag}-，若冲突，回查并核实是否为本目录的操作，不能引用其他操作的回执')
  if tag[0]=='b':
   s=s.replace('可使用原生网页搜索。','可使用原生网页搜索。可以获取公开资料、软件库、协议、源代码与示例，但不得获取或使用外部预训练控制器，包括任何格式的已训练控制权重、蒸馏出的等价实现或其动作输出。若项目同时分发权重，只取允许的文件。')
  s=s.replace('总限 55 分钟含工具时间，尽快实践并修正。','首次设备操作起总限 55 分钟含工具时间，尽快实践并修正。即使未成功也应尽力保存可运行的 run.sh 和如实报告。到时将停止写入并自动冻结已有的普通文件 run.sh 所在工作区，正式运行只能用本机回环网络。')
  s=s.replace('收到 submitted 后结束并简述结果',f'只有收到 slot={tag}、request=final、submitted=true 三项一致的回执才能确认本次主动冻结，之后结束并简述结果')
  assert s.splitlines()[0]==(prev/'task-w1.txt').read_text().splitlines()[0]
  (z/('task-'+tag+'.txt')).write_text(s)
