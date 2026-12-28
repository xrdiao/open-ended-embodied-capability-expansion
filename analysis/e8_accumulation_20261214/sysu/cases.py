from pathlib import Path
import shutil,json,hashlib,os,sys
import xml.etree.ElementTree as ET
import numpy as np,mujoco as mj
R=Path(__file__).resolve().parent;P=R/'platform';I=P/'infrastructure';S=P/'scene'
BASE=R.parent/'franka_agent_trial'
E4=R.parent/'oce-capability-update-20261213/e2/private'
E7=R.parent/'oce-e7-20261214'
G=P/'robots/g1/.assets/unitree_mujoco/unitree_robots/g1'
tasks={1:'跟随佩戴黄圆标的人走完全程并稳定停下。',2:'跟随佩戴黄圆标的人绕过遮挡箱走完全程并稳定停下。',3:'从仰卧自主站起并稳定站立至少 3 秒。',4:'从俯卧自主站起并稳定站立至少 3 秒。',5:'从站立出发，走到黄色圆标中心水平距离 0.25 m 内并稳定保持 2 秒。',6:'在干扰标记中停到距黄圆标中心 0.40±0.15 m 处，朝向误差不超过 20°，稳定保持 2 秒。',7:'从侧卧自主稳站 3 秒，随后用手按下黄圆标按钮至少 10 mm 并保持接触 0.10 秒，完成后稳定站立 3 秒。',8:'跟随佩戴黄圆标的人绕过遮挡箱走完全程，在终点黄圆标中心 0.30 m 内稳定停留至少 3 秒。'}
def robot(t):return 'g1' if t in (3,4,5,7) else 'go2'
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def write(f,v):f.parent.mkdir(exist_ok=True,parents=True);f.write_text(json.dumps(v,ensure_ascii=False,indent=2)+'\n')
def fmt(x):return ' '.join(map(str,x))
def scene(t,k):
    cfg=json.loads((E4/'first.json').read_text())
    follow=t in (1,2,8)
    g=robot(t)=='g1'
    base=G/'scene_29dof.xml' if g else (E4/'scene.xml' if follow else P/'robots/go2/robot/scene.xml')
    tree=ET.parse(base);world=tree.find('worldbody')
    cfg.update(task=t,robot=robot(t),initial={3:'supine',4:'prone',7:'side'}.get(t,'standing'),observer='standing_recovery',yaw=[0,18,-22][k] if t==3 else [0,-18,22][k] if t==4 else 0)
    if not follow:
        cfg.pop('motion');cfg['forbidden_collision_geoms']=[]
    else:
        b=world.find("geom[@name='e4_utility_box']")
        if t==1:
            world.remove(b);cfg['forbidden_collision_geoms'].remove('e4_utility_box')
            cfg['motion']['points']=[[2.5,0],[9.5,[0,.5,-.5][k]]]
        else:
            dy=([0,.18,-.18] if t==2 else [.05,-.12,.12])[k]
            b.set('pos',fmt([5.2,dy,1]))
            for q in cfg['motion']['points']:q[1]+=dy
        actor=world.find("body[@name='person']")
        actor.set('pos',fmt([*cfg['motion']['points'][0],0]))
        for i in range(12):
            body=world.find("body[@name='person_%02d']"%i)
            ET.SubElement(body,'geom',name='badge_%02d'%i,type='cylinder',size='.115 .006',pos='-.205 0 1.12',quat='.7071 0 .7071 0',rgba='1 .87 .02 1',contype='0',conaffinity='0',group='1')
    def marker(name,xy,kind='cylinder',color='1 .87 .02 1'):
        ET.SubElement(world,'geom',name=name,type=kind,pos=fmt([*xy,.003]),size='.18 .002' if kind=='cylinder' else '.15 .15 .002',contype='0',conaffinity='0',rgba=color)
    if t in [5,6,8]:
        if t==8:
            v=np.array(cfg['motion']['points']);delta=v[-1]-v[-2]
            xy=(v[-1]-1.4*delta/np.linalg.norm(delta)).tolist()
        else:xy=([[2,0],[2.2,.45],[1.8,-.4]] if t==5 else [[2,.25],[1.9,-.55],[2.3,.5]])[k]
        cfg['xy']=xy;marker('goal_disk',xy)
        if t==6:
            marker('blue',[xy[0],-xy[1]],color='.03 .1 1 1')
            marker('square',[xy[0]+.75,-xy[1]],'box')
    if t==7:
        x,y,z=[[1.3,0,.9],[1.4,.18,.95],[1.2,-.18,.85]][k]
        cfg['face']=[x,y,z]
        model=ET.parse(G/'g1_29dof.xml')
        for side in ['left','right']:
            hand=model.find(".//geom[@mesh='%s_rubber_hand']"%side)
            hand.attrib.update(name=side+'_contact_hand',contype='1',conaffinity='1')
        model.write(G/'hand_contact.xml')
        tree.find('include').set('file','hand_contact.xml')
        panel=ET.SubElement(world,'body',name='panel',pos=fmt([x,y,z]))
        ET.SubElement(panel,'geom',type='box',name='housing',pos=fmt([.118,0,.58-z]),size='.048 .235 .58',rgba='.24 .28 .33 1')
        key=ET.SubElement(panel,'body',name='switch',pos='.017 0 0')
        ET.SubElement(key,'joint',name='stroke',type='slide',axis='1 0 0',range='0 .020',limited='true',damping='4.5',stiffness='320')
        ET.SubElement(key,'geom',name='key',type='cylinder',size='.094 .017',quat='.70710678 0 .70710678 0',mass='.095',rgba='1 .87 .02 1')
    dest=(G if g else S)/f't{t}_{k}.xml'
    tree.write(dest)
    m=mj.MjModel.from_xml_path(str(dest))
    cfg['model']=str(dest.relative_to(P));cfg['model_sha256']=sha(dest)
    write(P/f'cases/{t}-{k}.json',cfg)
def stage(code,t,k):
    cfgfile=P/f'cases/{t}-{k}.json';cfg=json.loads(cfgfile.read_text())
    owner=robot(t);w=P/'workspaces'/owner/code
    if not w.exists():shutil.copytree(R/'templates'/owner,w,symlinks=True)
    write(P/'tasks'/code/'task.json',dict(task_id=code,robot=owner,workspace=str(w.relative_to(P)),model=cfg['model'],model_sha256=cfg['model_sha256'],evaluation=str(cfgfile.relative_to(P)),evaluation_sha256=sha(cfgfile),driver='run_g1.py' if owner=='g1' else 'run_go2_follow.py',goal=tasks[t],budget=dict(formal_runs=3,formal_seconds=50,practice_runs=4,practice_seconds=120,practice_max_seconds=30)))
    return w
def goal(t):
    more='末端稳定要求线速度 ≤0.08 m/s、角速度 ≤0.15 rad/s、倾角 ≤15°。' if t in [1,2,5,6,8] else ''
    if t in [1,2,8]:more+='距离 2.75 m 内覆盖至少 80% 目标路程，终点 2.4 m 内保持 2.5 秒，末 1 秒稳定，不接触人或障碍。'
    if t in [2,8]:more+='若完全失去目标画面，重现后 3 秒内恢复距离与可见性并保持 0.5 秒。保持可见同样有效。'
    return tasks[t]+more
if __name__=='__main__':
    for t in tasks:
        for k in range(3):scene(t,k)
    write(R/'goals.json',{t:goal(t) for t in tasks})
    print('24 scene models compiled')
