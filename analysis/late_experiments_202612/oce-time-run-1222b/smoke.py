from local_device import *
sys.path.insert(0,str(BASE/'runner'))
import native,control_r2 as ctl,background as bg
cfg=read(BASE/'SEATS.json')
assert len(cfg['order'])==24
assert not list((BASE/'runner/channels').iterdir())
assert not list((BASE/'scratch').iterdir())
with tempfile.TemporaryDirectory(dir=BASE/'test') as td:
 d=P(td);w=d/'check02';w.mkdir();a=d/'session';a.mkdir()
 cmd=native.launch_command(w,a,True);cmd=cmd[:cmd.index('/usr/bin/python3')]
 cmd+=['/bin/bash','-ec','test ! -e /home/lihe/atest; test ! -e /scene/private; test ! -e /scene/run.py; python -c "import mujoco,numpy,onnxruntime;print(mujoco.__version__)"; touch /scene/ok; getent hosts github.com; test -f /work/ok; git --version; curl -fsSL -o /tmp/t --max-time 18 https://raw.githubusercontent.com/numpy/numpy/main/README.md; wc -c /tmp/t']
 call=sp.run(cmd,capture_output=True,text=True);print('native direct',call.returncode,call.stdout,call.stderr)
 assert (d/'work/ok').exists()
 r=offshell(w,'set -e; test ! -e /home/lihe/atest; test ! -e /session; python -c "import socket,onnxruntime,mujoco;print(socket.if_nameindex());assert all(v==\'lo\' for _,v in socket.if_nameindex())"',30)
 print(r);assert r['exit']==0
 bg.DISPATCH=d
 for i,s in enumerate(cfg['order']):
  if i>=2:
   assert bg.choose()==None
   save(d/(cfg['order'][i-2]+'.closed.json'),{})
  assert bg.choose()==s
  save(d/(s+'.start.json'),dict(pid=99999999))
 for s in cfg['order'][-2:]:save(d/(s+'.closed.json'),{})
 assert bg.choose()=='DONE'
 print('Queue simulated 24 slots, 2 concurrent; no solver invoked')
 from download import download
 res=download('https://raw.githubusercontent.com/numpy/numpy/main/README.md',d/'work',d/'work',BASE/'test/download.json',time.time()+120)
 print(res)
 assert res['bytes']>500 and 'NumPy' in (d/'work'/res['file']).read_text()
old=BASE.parent/'oce-supp-run-1221c/runner/dispatch'
assert read(old/'check.json')['manual_hold'] and read(old/'pause.json')['reason']=='user_requested'
print("TESTS PASSED")

