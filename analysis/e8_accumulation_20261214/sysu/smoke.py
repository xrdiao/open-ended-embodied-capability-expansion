from cases import *
import subprocess
for t in map(int,sys.argv[1:]):
    code='CHECK'+str(t)
    w=stage(code,t,0)
    (w/'work/example.py').write_text("import os,time\ndef record():print('PUBLIC',os.getenv('ROS_DOMAIN_ID'),flush=True)\nrecord()\ntime.sleep(1.2)\n")
    z=subprocess.run(['./session','practice','--seconds','4','--','python','work/example.py'],cwd=w,capture_output=True,text=True,timeout=65)
    print(t,z.returncode,z.stdout[-240:],z.stderr[-340:])
    d=sorted((P/'runs'/code).glob('practice_*'))[-1]
    print((d/'driver.log').read_text()[-600:])
    print(list((w/'evidence'/d.name).glob('invoked*')), (d/'monitor.npz').exists())
    if (w/'evidence'/d.name/'program.log').exists():print((w/'evidence'/d.name/'program.log').read_text()[-300:])
