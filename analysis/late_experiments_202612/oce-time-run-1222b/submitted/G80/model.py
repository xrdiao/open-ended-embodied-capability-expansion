"""Kinematic and inertial approximation of the G1 used for torque control."""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

def fmt(values):
    return ' '.join(f'{x:.9g}' for x in values)

def body(name, position, mass, com, inertia, axis=None, tilt=None, armature=.02, damping=.12):
    attrs = f'name="{name}_link" pos="{fmt(position)}"'
    if tilt is not None:
        attrs += f' quat="{fmt(tilt)}"'
    xml = f'<body {attrs}>'
    xml += f'<inertial mass="{mass}" pos="{fmt(com)}" diaginertia="{fmt(inertia)}"/>'
    if axis is not None:
        xml += f'<joint name="{name}" axis="{fmt(axis)}" armature="{armature}" damping="{damping}"/>'
    return xml

def model():
    x, y, z = np.eye(3)
    hip_tilt = Rotation.from_rotvec(-y*.174532925).as_quat(scalar_first=True)
    knee_tilt = Rotation.from_rotvec(y*.174532925).as_quat(scalar_first=True)
    xml = ['''<mujoco model="G1 approximation">
    <compiler angle="radian" autolimits="true" balanceinertia="true"/>
    <option timestep=".002" integrator="implicitfast" cone="elliptic"/>
    <worldbody>
    <geom type="plane" size="0 0 0.1" friction="0.8 0.02 0.001"/>
    <body name="pelvis">
    <freejoint/>
    <inertial pos="0 0 -.075" mass="3.813" diaginertia=".010 .010 .008"/>
    ''']
    for side, s in (('left',1), ('right',-1)):
        def leg(name, *args, **kwargs):
            xml.append(body(side+'_'+name, *args, **kwargs))
        leg('hip_pitch',(0,s*.064452,-.1027),1.35,(.003,s*.045,-.025),(.002,.002,.002),y,armature=.045)
        leg('hip_roll',(0,s*.052,-.030465),1.52,(.023,-s*.002,-.075),(.008,.008,.003),x,hip_tilt,.055)
        leg('hip_yaw',(.025001,0,-.12412),1.70,(-.040,-s*.006,-.055),(.009,.009,.003),z,armature=.045)
        leg('knee',(-.078273,s*.0021489,-.17734),1.93,(.006,0,-.125),(.022,.022,.004),y,knee_tilt,.055)
        leg('ankle_pitch',(0,-s*.000094445,-.30001),.074,(0,0,0),(.0001,.0001,.0001),y,armature=.024)
        leg('ankle_roll',(0,0,-.017558),.608,(.026,0,-.014),(.00042,.00165,.00171),x,armature=.024)
        for a in (-.048,.115):
            for b in (-.025,.025):
                xml.append(f'<geom type="sphere" pos="{a} {b} -.03" size=".005" friction=".8 .02 .001" solref=".008 1"/>')
        xml.append('</body>'*6)

    xml.append(body('waist_yaw',(0,0,0),.214,(0,0,.025),(.0004,.0004,.0004),z,armature=.045))
    xml.append(body('waist_roll',(-.0039635,0,.044),.086,(0,0,0),(.0002,.0002,.0002),x,armature=.024))
    xml.append('''<body name="torso_link">
    <joint name="waist_pitch" axis="0 1 0" armature=".024" damping=".12"/>
    <inertial mass="9.504" pos="0.002 0 .140" diaginertia=".125 .095 .070"/>
    ''')
    for side, s in (('left',1), ('right',-1)):
        def arm(name, *args, **kwargs):
            xml.append(body(side+'_'+name, *args, **kwargs))
        arm('shoulder_pitch',(.0039563,s*.10022,.24778),.718,(0,s*.035,-.012),(.0019,.0016,.0013),y,
            (.992777,s*.119974,1.02843e-5,-s*8.51165e-5),.013)
        arm('shoulder_roll',(0,s*.038,-.013831),.643,(0,s*.009,-.057),(.0017,.0016,.0006),x,
            (.992777,-s*.119974,0,0),.013)
        arm('shoulder_yaw',(0,s*.00624,-.1032),.734,(.012,0,-.045),(.0022,.0023,.0008),z,armature=.013)
        arm('elbow',(.015783,0,-.080518),.60,(.064,s*.003,-.009),(.0007,.0018,.0018),y,armature=.013)
        arm('wrist_roll',(.100,s*.00188791,-.010),.085,(.014,0,0),(.0001,.0001,.0001),x,armature=.005)
        arm('wrist_pitch',(.038,0,0),.085,(.020,0,0),(.0001,.0001,.0001),y,armature=.005)
        arm('wrist_yaw',(.046,0,0),.30,(.028,0,0),(.00025,.00055,.00055),z,armature=.005)
        xml.append('</body>'*7)
    xml.append('</body>'*4+'</worldbody></mujoco>')
    return mj.MjModel.from_xml_string(''.join(xml))

def ref_joints(reference):
    rot = [Rotation.from_quat(quat, scalar_first=True) for quat in reference['wxyz'].transpose(1,0,2)]
    q = np.zeros((len(reference['time']),29))
    q[:,12:15] = (rot[0].inv()*rot[1]).as_euler('ZXY')
    for offset, side in enumerate((1,-1)):
        o = 6*offset
        h, k, f = [i+o for i in (2,3,4)]
        q[:,o:o+3]=(rot[0].inv()*rot[h]).as_euler('YXZ')
        q[:,o]+=.174532925
        q[:,o+3]=(rot[h].inv()*rot[k]).as_euler('YXZ')[:,0]-.174532925
        q[:,o+4:o+6]=(rot[k].inv()*rot[f]).as_euler('YXZ')[:,:2]
        a = 15+offset*7
        shoulder = Rotation.from_quat((.992777,side*.119974,1.02843e-5,-side*8.51165e-5),scalar_first=True)
        q[:,a:a+3] = (shoulder.inv()*rot[1].inv()*rot[5+o]).as_euler('YXZ')
        q[:,a+1] += side*.240000
        q[:,a+3] = (rot[5+o].inv()*rot[6+o]).as_euler('YXZ')[:,0]
    return q

def set_kinematics(m,d,q):
    d.qpos[:] = q
    mj.mj_kinematics(m,d)
    mj.mj_comPos(m,d)

if __name__=='__main__':
    r=np.load('reference.npz')
    q=ref_joints(r)
    m=model()
    d=mj.MjData(m)
    ids=[m.body(name).id for name in r['body']]
    positions=[]; angles=[]
    for i in range(len(q)):
        set_kinematics(m,d,np.r_[r['xyz'][i,0],r['wxyz'][i,0],q[i]])
        positions.append(d.xpos[ids]-r['xyz'][i])
        a=Rotation.from_quat(d.xquat[ids],scalar_first=True).inv()*Rotation.from_quat(r['wxyz'][i],scalar_first=True)
        angles.append(a.magnitude())
    print('mass',m.body_subtreemass[1])
    print('joint initial/min/max',np.round(np.stack((q[0],q.min(0),q.max(0)),1),3))
    print('max position errors',np.abs(positions).max(0).round(7))
    print('max angle errors',np.abs(angles).max(0).round(7))
    set_kinematics(m,d,np.r_[[0,0,.8,1,0,0,0],[-.2,.15,0,.4,-.2,0,-.2,-.15,0,.4,-.2,0,0,0,0,0,.2,0,1,0,0,0,0,-.2,0,1,0,0,0]])
    print('initial feet',d.xpos[[m.body('left_ankle_roll_link').id,m.body('right_ankle_roll_link').id]])
    print('initial COM',d.subtree_com[1])
    print([x for x in dir(mj) if 'jac' in x.lower() or 'rne' in x.lower()])
