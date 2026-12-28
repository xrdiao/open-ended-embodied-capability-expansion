from pathlib import Path as P
t=P('../oce-dispatch-v2-time-1222b/runner/native.py')
v=t.read_text().replace("cmd+=['--ro-bind',str((base/", "cmd+=['--ro-bind',str(Path('/etc/resolv.conf').resolve()),str(Path('/etc/resolv.conf').resolve()),'--ro-bind',str((base/").replace("([] if ONLINE else ['shell'])","(['download'] if ONLINE else ['shell'])")
t.write_text(v);P('runner/native.py').write_text(v)
for f in P('seats').glob('*/DEVICE.txt'):
 v=f.read_text()
 if '/scene' in v and 'download' not in v:f.write_text(v+'download 操作的 command 可填公开 HTTPS URL 或 wheel 包名，文件放入当前工作目录。')

