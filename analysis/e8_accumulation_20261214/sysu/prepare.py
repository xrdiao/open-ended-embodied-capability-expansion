from cases import *
def patch(f,a,b):
    s=f.read_text();assert a in s,a;f.write_text(s.replace(a,b))
def reset(src,dst):shutil.copy2(src,dst)
for n in ['recovery.py','task.py','run_g1.py']:
    reset(E7/'platform/infrastructure'/n,I/n)
reset(BASE/'infrastructure/run_go2_follow.py',I/'run_go2_follow.py')
patch(I/'task.py',"model=(ws/(model or 'robot/scene.xml')).resolve()","model=(ROOT/meta['model']).resolve()")
patch(I/'task.py',"if not model.is_relative_to(ws) or not model.is_file()","if not model.is_relative_to(ROOT) or not model.is_file()")
patch(I/'recovery.py',"def place(p,pose):","def place(p,pose,angle=0):")
patch(I/'recovery.py',"p.set_mode('damp')","if pose!='standing':p.set_mode('damp')")
patch(I/'recovery.py',"pose,0,[0.,0.]","pose,angle,[0.,0.]")
patch(I/'run_g1.py',"    place(p,pose)","    place(p,pose,cfg['yaw'])\n    from e8_monitor import Monitor\n    mon=Monitor(p.m,cfg,a.record_dir)")
patch(I/'run_g1.py',"if p.tick%5==0:measurement.sample(p)","if p.tick%5==0:measurement.sample(p);mon.sample(p.d)")
patch(I/'run_g1.py',"measurement.finish(p,error)","measurement.finish(p,error)\n        mon.close()")
person=(E4/'run_person.py').read_text().split('class WalkingPerson')[1].split('class RecordedBridge')[0]
person='import math\nclass WalkingPerson'+person.replace('driver.MovingTarget','MovingTarget').replace('        sample["private_visibility"] = visibility(self.model, data, sample["target_xy"])','')
f=I/'run_go2_follow.py'
patch(f,'def main():',person+'\ndef main():')
patch(f,'motion=MovingTarget(','motion=WalkingPerson(')
patch(f,'    ChannelFactoryInitialize(domain',"""    from e8_monitor import Monitor
    mon=Monitor(p.m,meta,x.record_dir)
    ChannelFactoryInitialize(domain""")
patch(f,'if observer:observer.sample','if tick%5==0:mon.sample(p.d)\n                if observer:observer.sample')
patch(f,'        b.perception.close()','        b.perception.close()\n        mon.close()')
for r in ['go2','g1']:
    w=R/'templates'/r
    if r=='go2' and not w.exists():
        shutil.copytree(R/'templates/g1',w,symlinks=True,ignore=shutil.ignore_patterns('robot','sdk'))
        shutil.copytree(P/'robots/go2/robot',w/'robot')
        (w/'sdk').symlink_to('../../../robots/go2/vendor/unitree_sdk2_python')
    desc=(BASE/'infrastructure/go2_edu_sim/INTERFACE.md').read_text().replace('启动回执及 ros_env.sh','环境变量 GO2_SDK_DOMAIN_ID 或 ROS_DOMAIN_ID') if r=='go2' else (E7/'platform/workspaces/g1/CHECK/INTERFACE.md').read_text().split('## 本地运行')[0]
    (w/'INTERFACE.md').write_text(desc+"""
仿真程序通过 ./session practice [--gpu] -- COMMAND [ARGS...] 启动。开发初态固定，最多四次，各 30 仿真秒。在 ./session dev -- COMMAND 环境可检查依赖，./session status 查看时间。练习返回公开日志和 evidence/ 下的证据。保存相对路径的入口与依赖。./session ready [--gpu] -- COMMAND [ARGS...] 提交并冻结完整工作目录和入口。正式每次 50 仿真秒，到期使用最后登记的入口。每任务 1200 墙钟秒，任务间保留 work/ 和 artifact-cache/。可联网，不能接入实机、访问私有研究资料、历史对话或评分器。每次均从新仿真实例开始。当前目录为程序工作目录，Python 可用 work/deps、sdk、sdk_deps。""")
    for n in ['interface.json','TASK.txt','AGENTS.md']:(w/n).unlink(missing_ok=True)
    reset(E7/'platform/workspaces/g1/CHECK/env.sh',w/'env.sh')
    patch(w/'env.sh','export PYTHONPATH="','export PYTHONPATH="$_ws/invocation:$_ws/work:$_ws/work/skills/robot-skill-runtime:')
    (w/'invocation').mkdir(exist_ok=True)
    shutil.copy2(R/'capture.py',w/'invocation/sitecustomize.py')
for n in ['autonomous-robot-task-execution','robot-skill-runtime','capability-acquisition']:
    shutil.copytree(BASE/'skills'/n,R/'oce/work/skills'/n,dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__','.git','tests'))
(R/'oce/work/skills/CAPABILITY_INDEX.md').write_text('# 能力索引\n')
shutil.copy2(BASE/'skills/update_index.py',R/'oce/work/skills/update_index.py')
