import ctypes,os,sys,json,time,select
from pathlib import Path
p=Path("runner/dispatch")
fdlib=ctypes.CDLL(None,use_errno=True)
fd=fdlib.inotify_init1(0)
assert fd>=0 and fdlib.inotify_add_watch(fd,bytes(p),128|8)>=0
first=sys.argv[1]=='first'
deadline=time.monotonic()+(210 if first else 48*3600+120)
while True:
 if (p/'BATCH_TERMINAL.json').exists():
  print((p/'BATCH_TERMINAL.json').read_text());break
 if first:
  a=list(p.glob("*.running.json"))
  if a:
   print('FIRST_RECEIPT',a[0].name,a[0].read_text());break
  if (p/'pause.json').exists():
   print('PRECHECK',json.loads((p/'pause.json').read_text())['reason']);break
 timeout=deadline-time.monotonic()
 if timeout<=0 or not select.select([fd],[],[],timeout)[0]:
  print("No terminal event within window");sys.exit(2)
 os.read(fd,65536)

