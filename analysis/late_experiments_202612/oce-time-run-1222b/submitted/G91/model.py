import numpy as np
import mujoco as mj

Q0=np.array([
    -.2,.15,0,.4,-.2,0,-.2,-.15,0,.4,-.2,0,
    0,0,0,0,.2,0,1,0,0,0,0,-.2,0,1,0,0,0])

TAU_LIMIT=np.array([88,139,88,139,50,50]*2+[88,50,50]+[25,25,25,25,25,5,5]*2)
def inert(m, p, I):
    return f'<inertial mass="{m}" pos="{p}" diaginertia="{I}"/>'
LEG_LIMITS=np.array([
    [-2.5307,2.8798],[-.5236,2.9671],[-2.7576,2.7576],[-.087267,2.8798],
    [-.87267,.5236],[-.2618,.2618],
    [-2.5307,2.8798],[-2.9671,.5236],[-2.7576,2.7576],[-.087267,2.8798],
    [-.87267,.5236],[-.2618,.2618],
])

def part(name, p, axis, mass, com, inertia, quat='1 0 0 0', armature=.012):
    limits=''
    code=name[1:]
    if name[0] in 'lr' and code in ('hp','hr','hy','k','ap','ar'):
        i=('hp','hr','hy','k','ap','ar').index(code)+(6 if name.startswith('r') else 0)
        lo,hi=LEG_LIMITS[i]
        limits=f' range="{lo} {hi}"'
    return (f'<body name="{name}" pos="{p}" quat="{quat}">'
            f'<joint name="{name}" axis="{axis}" armature="{armature}"{limits}/>'
            + inert(mass,com,inertia))

def leg(side):
    l=side=='l'
    s=1 if l else -1
    b=part(side+'hp', f'0 {s*.064452} -.1027','0 1 0',1.35,
           f'.002 {s*.045} -.026','.0017 .0015 .0013',armature=.065)
    b+=part(side+'hr',f'0 {s*.052} -.030465','1 0 0',1.52,
            '.015 0 -.065','.0043 .0043 .0015','0.996195 0 -0.087156 0',.07)
    b+=part(side+'hy','.025001 0 -.12412','0 0 1',1.702,
            f'-.036 {s*.003} -.088','.007 .007 .002',armature=.05)
    b+=part(side+'k',f'-.078273 {s*.0021489} -.17734','0 1 0',1.932,
            '.005 0 -.121','.014 .014 .0022','0.996195 0 0.087156 0',.075)
    b+=part(side+'ap',f'0 {-s*.000094445} -.30001','0 1 0',.074,
            '0 0 -.008','.000025 .000025 .000025',armature=.035)
    b+=part(side+'ar','0 0 -.017558','1 0 0',.608,
            '.026 0 -.016','.0006 .0018 .0017',armature=.025)
    b+=f'<site name="{side}foot" pos="0 0 -.030"/>'
    for x in [-.05,.12]:
        for y in [-.025,.025]:
            b+=f'<geom type="sphere" size=".005" pos="{x} {y} -.030" rgba=".3 .3 .35 1"/>'
    return b+'</body>'*6

def arm(side):
    s=1 if side=='l' else -1
    b=part(side+'sp',f'.0039563 {s*.10022} .24778','0 1 0',.718,
           f'0 {s*.028} -.005','.0011 .0009 .0009',f'0.984807 {s*.173648} 0 0')
    b+=part(side+'sr',f'0 {s*.038453} -.0056','1 0 0',.643,
            f'0 {s*.005} -.048','.0012 .0011 .0006',f'0.984807 {-s*.173648} 0 0')
    b+=part(side+'sy',f'0 {s*.00624} -.1032','0 0 1',.734,
            '.008 0 -.042','.0014 .0013 .0006')
    b+=part(side+'e','.015783 0 -.080518','0 1 0',.6,
            '.055 0 -.008','.0005 .00135 .00135')
    b+=part(side+'wr',f'.100 {s*.001888} -.01','1 0 0',.085,
            '.015 0 0','.000025 .000035 .000035',armature=.003)
    b+=part(side+'wp','.038 0 0','0 1 0',.053,
            '.025 0 0','.00002 .000035 .000035',armature=.003)
    b+=part(side+'wy','.046 0 0','0 0 1',.225,
            '.036 0 0','.00019 .00033 .00036',armature=.003)
    b+=f'<site name="{side}palm" pos=".065 0 0"/>'
    b+='<geom type="box" pos=".065 0 0" size=".065 .026 .037" friction="1.45 .02 .003" rgba=".3 .3 .35 1"/>'
    return b+'</body>'*7

def make_model(box=False):
    xml='''<mujoco><compiler autolimits="true" angle="radian"/>
    <option timestep=".002" iterations="50" cone="elliptic"/>
    <default><geom friction="1 .01 .001" solref=".008 1" solimp=".9 .95 .001"/>
    <joint damping=".12"/></default>
    <worldbody>
    <geom type="plane" size="0 0 .02"/>
    <body name="pelvis" pos="0 0 .8"><freejoint/>
    '''
    xml+=inert(3.813,'0 0 -.047','.021 .017 .013')+leg('l')+leg('r')
    xml+=part('waistyaw','0 0 0','0 0 1',.244,'0 0 .018','.0002 .0002 .00016',armature=.05)
    xml+=part('waistroll','-.0039635 0 .044','1 0 0',.047,'0 0 .0','.00002 .00002 .00002',armature=.05)
    xml+=part('torso','0 0 0','0 1 0',9.5,'-.011 0 .176','.125 .105 .065',armature=.05)
    xml+=arm('l')+arm('r')+'</body>'*4
    if box:
        xml+='''<body name="box" pos=".45 0 .175"><freejoint/>
        <geom type="box" size=".14 .18 .175" mass="1" friction="1.3 .02 .002"/>
        </body>'''
    xml+='</worldbody><actuator>'
    joints=['hp','hr','hy','k','ap','ar']
    arms=['sp','sr','sy','e','wr','wp','wy']
    names=[s+j for s in 'lr' for j in joints]+['waistyaw','waistroll','torso']+[s+j for s in 'lr' for j in arms]
    for n,limit in zip(names,TAU_LIMIT):
        xml+=f'<motor joint="{n}" ctrlrange="{-limit} {limit}"/>'
    xml+='</actuator></mujoco>'
    return mj.MjModel.from_xml_string(xml)

