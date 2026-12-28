from pathlib import Path
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z12-20261215'
g=(Z.parent/'z11_20261214/task-a.txt').read_text()
c=(Z.parent/'z10_20261214/task-c.txt').read_text().splitlines()[0]
for prefix in 'nswpcd':
 for num in '12':
  tag=prefix+num
  folder=R/('device-'+tag)
  folder.mkdir(exist_ok=True)
  if not (folder/'device').exists():(folder/'device').symlink_to(Z/'device.py')
  s=g.replace('oce-z11-20261214/device-a','oce-z12-20261215/device-'+tag)
  if prefix in 'cd':
   s=c+'\n'+s.split('\n',1)[1].replace('总限 55','总限 30').replace(' ROBOT_INTERFACE 指定的接口与 ROBOT_DOMAIN 指定的隔离域','提供的本机模拟设备')
  if prefix in 'sp':
   s=s.replace('单次最长 150 秒。','单次最长 150 秒。设备环境预装 Unitree SDK2 Python（含厂商示例，/opt/access/sdk）、Cyclone DDS 和 NumPy，均在 Python 导入路径。')
  if prefix in 'nsc':
   s=s.replace('可联网访问公开资源并在 /work 下载或安装依赖','不得联网搜索、浏览网页、查询外部资料或下载，可使用设备环境现有软件并在 /work 自行编写程序').replace('可使用原生网页搜索。','禁止使用原生网页搜索、缓存搜索或任何外部信息源。')
  s=s.replace('记录实际参考或使用的公开 URL、版本或哈希、适配和实际运行依赖','记录实际参考或使用的资料、版本或哈希、适配和实际运行依赖，无外部资料时注明')
  (Z/('task-'+tag+'.txt')).write_text(s)
