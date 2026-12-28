from local_device import *
from collections import Counter
import random
import prepare
T=BASE.parent/'oce-dispatch-v2-time-1222b'
def patch(f,a,b):
 p=T/'runner'/f;z=p.read_text();assert z.count(a)==1,a
 p.write_text(z.replace(a,b))
n='native.py';b='background.py'
p=T/'runner'/n
v=(BASE.parent/'oce-dispatch-v2-time-1222a/runner'/n).read_text()
v=v[:v.index('        extra=work.parent')] + """        i=cmd.index('/scene')
        cmd[i-2:i]=['--bind',str(work)]
        cmd+=['--ro-bind',str((base/'.venv').resolve()),'/runtime','--symlink','/scene','/work','--setenv','PATH','/runtime/bin:/usr/bin:/bin','--setenv','PIP_DISABLE_PIP_VERSION_CHECK','1','--setenv','LANG','C.UTF-8','--setenv','OPENBLAS_NUM_THREADS','1','--setenv','OMP_NUM_THREADS','1']
""" + v[v.index('    cmd = cmd + ["--ro-bind"'):]
v=v[:v.index("            RULE=(workspace/")] + """            RULE=''
            DEVICE['description']=(workspace/'DEVICE.txt').read_text()
        DEVICE['inputSchema']['properties']['operation']['enum']=([] if ONLINE else ['shell'])+['robot','result','submit']
""" + v[v.index('        cmd = launch_command'):]
v=v.replace('Use the isolated device. shell runs bash in persistent /work. robot command is just a public scene number, running solve.py. fetch uses the resource syntax in TASK if authorized. submit freezes solve.py permanently. Pass a fresh request ID except for result.','Use the device.').replace(', "fetch"','')
v=v.replace("cmd+=['--enable','shell_tool']","cmd+=['--enable','shell_tool','--disable','multi_agent_v2']")
v=v.replace('        try:\n            result = Native',"""        if not args.probe:
            from threading import Timer
            def cutoff():
                (args.channel/'stop').write_text('development wall budget elapsed')
                if process.poll() is None:process.terminate()
            timer=Timer(max(0,launched+cfg['seconds']-time.time()),cutoff)
            timer.daemon=True;timer.start()
        try:
            result = Native""").replace('    args = parser.parse_args()','    args = parser.parse_args()\n    launched=time.time()').replace('            save(args.channel / "terminal.json", result)','            if not args.probe:timer.cancel()\n            save(args.channel / "terminal.json", result)')
p.write_text(v)
(T/'runner'/b).write_text((BASE.parent/'oce-dispatch-v2-supp1221d/runner'/b).read_text())
patch(b,"            save(marker(seat,'sealed'),dict(at=time.time()))","""            a=subprocess.run([str(BASE/'.venv/bin/python'),'-B','local_device.py'],cwd=BASE,input=json.dumps(dict(seat=seat,operation='_close')),capture_output=True,text=True,timeout=300)
            if a.returncode:note(seat,'seal_error',detail=a.stderr[-1000:])
            save(marker(seat,'sealed'),dict(at=time.time(),rc=a.returncode))""")
patch(b,"    if len(active)>=2:return None","""    if len(active)>=2:return None
    other=0
    for cmd in Path('/proc').glob('[0-9]*/cmdline'):
        try:args=cmd.read_bytes().split(b'\\0')
        except OSError:continue
        if any(b'/atest/oce-' in arg and arg.endswith(b'/runner/native.py') and not arg.startswith(bytes(ROOT)+b'/') for arg in args[:5]):other+=1
    if len(active)+other>=2:return None""")
patch(b,"    if pause and pause['generation']","    if pause and pause.get('reason')=='user_requested':return False\n    if pause and pause['generation']")
patch(b,"lanes=2,order=PLAN","lanes=2,global_cap=2,order=PLAN")
patch(b,"        record=dict(at=time.time(),concurrency=2","        record=dict(at=time.time(),concurrency=2")
patch(b,"    term=native.get('terminal') or {}","    term=native.get('terminal') or {}")
patch(b,"            save(marker(seat,'identity'),dict(session=local['session'],turn=local['turns'][0],seen_at=time.time()))","""            save(marker(seat,'identity'),dict(session=local['session'],turn=local['turns'][0],seen_at=time.time(),web_search=SEATS['seats'][seat]['web_search']))""")
patch(b,"    for item in local['pending']:","""    # A successful native shell invocation is tool evidence even before the first robot call.
    firsttool=marker(seat,'first_tool')
    if not firsttool.exists() and (channel/'native.jsonl').is_file():
        for l in (channel/'native.jsonl').read_text().splitlines():
            try:z=json.loads(l)
            except ValueError:continue
            it=z.get('params',{}).get('item',{})
            if z.get('type')=='item/completed' and ((it.get('type')=='commandExecution' and it.get('exitCode')==0) or (it.get('type')=='webSearch' and it.get('results'))):
                save(firsttool,dict(at=z['at'],kind=it['type'],id=it['id']))
                break
    for item in local['pending']:""")
for f in ['start_batch.sh','runner/native.py','runner/control_r2.py','runner/guard.py','runner/background.py']:shutil.copy2(T/f,BASE/f)
seats={}
rng=random.Random(12222026)
ids=iter(rng.sample(range(10,100),24))
for rep in range(1,4):
 groups=['early','mid','now','offline'];rng.shuffle(groups)
 # pair different tasks and time conditions, rotate order within each block
 for j,g in enumerate(groups):
  pair=[('dance',g),('box',groups[(j+rep)%4])]
  rng.shuffle(pair)
  for task,group in pair:
   s='G%d'%next(ids);w=BASE/'seats'/s
   x=prepare.provision(w,group,task)
   assert x==read(R/'private/plans.json')[task+'-'+group]
   desc=('当前独立工作目录 /scene。' if x['online'] else 'shell 操作的 command 在独立工作目录 /work 中执行 bash 命令。')+'设备说明见 DEVICE.md。robot 操作用 command 指定 P1、P2 或 P3 练习运行 run.py。submit 操作冻结工作目录中的 run.py、相对路径依赖及附件，交付后不可更改。未主动提交则在结束时冻结现有 run.py 及同目录内容。每次使用新的 request 编号，result 可用原编号查回执。'
   (w/'DEVICE.txt').write_text(desc)
   seats[s]=dict(**x,task=task,group=group,rep=rep,condition='A0',prior='',enabled=True,scenes=3,phase=1,brief=digest(w/'TASK.txt'))
assert len(seats)==24 and set(Counter((x['task'],x['group']) for x in seats.values()).values())=={3}
save(BASE/'SEATS.json',dict(order=list(seats),seats=seats))
print([(s,x['task'],x['group']) for s,x in seats.items()])

