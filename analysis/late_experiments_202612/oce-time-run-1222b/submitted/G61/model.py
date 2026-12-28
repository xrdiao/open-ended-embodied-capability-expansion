"""Local rigid-body approximation of the G1 kinematic tree."""
import mujoco
import numpy as np

FOOT_NAMES = ('left_ankle_roll_link', 'right_ankle_roll_link')
CORNERS = np.array([[-.05, -.025, -.03], [-.05, .025, -.03],
                    [.12, -.025, -.03], [.12, .025, -.03]])
SOLE_HEIGHT = .035

def make_model():
    parts = ['<mujoco model="g1_tracking"><compiler angle="radian"/>'
             '<option timestep=".002" integrator="implicitfast" gravity="0 0 -9.81"/>'
             '<default><joint damping="0.12" armature="0.012"/>'
             '<geom friction="0.8 0.02 0.001" solref=".012 1"/></default>'
             '<worldbody><geom type="plane" size="4 4 0.1" group="3"/>']

    def body(name, pos, mass, center, inertia, axis=None, quat=None, armature=None):
        def vec(values):
            return ' '.join(str(value) for value in values)
        parts.append(f'<body name="{name}" pos="{vec(pos)}"'
                     + (f' quat="{vec(quat)}">' if quat is not None else '>'))
        parts.append(f'<inertial pos="{vec(center)}" mass="{mass}" diaginertia="{vec(inertia)}"/>')
        if axis is None:
            parts.append('<freejoint name="root"/>')
        else:
            arm = f' armature="{armature}"' if armature is not None else ''
            parts.append(f'<joint name="{name[:-5]}" axis="{vec(axis)}"{arm}/>')

    xyz = np.eye(3).astype(int)
    ax, ay, az = xyz
    p10 = (np.cos(np.pi / 36), 0, np.sin(np.pi / 36), 0)
    m10 = (p10[0], 0, -p10[2], 0)
    body('pelvis', (0,0,0), 3.81, (0,0,-.075), (.014,.013,.010))
    for name, side in (('left',1), ('right',-1)):
        def limb(name_tail, *args, **kw):
            body(name + '_' + name_tail + '_link', *args, **kw)
        limb('hip_pitch', (0,side*.064452,-.1027), 1.35, (.002,side*.048,-.027),
             (.0022,.0019,.0021), ay)
        limb('hip_roll', (0,side*.052,-.030465), 1.52, (.023,0,-.055),
             (.004,.0038,.0022), ax, m10, .024)
        limb('hip_yaw', (.025001,0,-.12412), 1.702, (-.057,side*.01,-.07),
             (.006,.006,.002), az)
        limb('knee', (-.078273,side*.0021489,-.17734), 1.932, (.005,side*.003,-.12),
             (.014,.014,.0018), ay, p10, .024)
        limb('ankle_pitch', (0,-side*.000094445,-.30001), .074, (0,0,-.006),
             (.00004,.00004,.00004), ay, armature=.018)
        limb('ankle_roll', (0,0,-.017558), .608, (.026,0,-.017),
             (.0005,.0015,.0018), ax, armature=.018)
        for corner in CORNERS:
            location = ' '.join(str(value) for value in corner)
            parts.append(f'<geom type="sphere" size=".005" pos="{location}"/>')
        parts.append('</body>'*6)

    body('waist_yaw_link', (0,0,0), .214, (0,0,.02), (.00015,.00015,.00017), az)
    body('waist_roll_link', (-.0039635,0,.044), .086, (0,0,0),
         (.00005,.00005,.00005), ax)
    body('torso_link', (0,0,0), 9.55, (.003,0,.165), (.21,.17,.08), ay)
    for name, side in (('left',1), ('right',-1)):
        def limb(name_tail, *args, **kw):
            body(name + '_' + name_tail + '_link', *args, **kw)
        fixed = (.990264,side*.139201,.0000138722,-side*.0000985353)
        shoulder_roll = (.990268, -side*.139173, 0, 0)
        limb('shoulder_pitch', (.0039563,side*(.10022 if side==1 else .10021),.24778),
             .718, (0,side*.035,-.012), (.0008,.0006,.0007), ay, fixed)
        limb('shoulder_roll', (0,side*.038,-.013831), .643, (0,side*.007,-.057),
             (.0015,.0014,.00055), ax, shoulder_roll)
        limb('shoulder_yaw', (0,side*.00624,-.1032), .734, (.011,0,-.042),
             (.0016,.0015,.00062), az)
        limb('elbow', (.015783,0,-.080518), .60, (.065,0,-.011),
             (.0005,.0024,.0024), ay)
        limb('wrist_roll', (.1,side*.00188791,-.01), .085, (.01,0,0),
             (.00006,.00006,.00006), ax, armature=.004)
        limb('wrist_pitch', (.038,0,0), .133, (.014,0,0),
             (.0001,.00015,.00015), ay, armature=.003)
        limb('wrist_yaw', (.046,0,0), .24, (.045,0,0),
             (.00018,.00055,.00053), az, armature=.003)
        parts.append('</body>'*7)
    parts.append('</body>'*4 + '</worldbody></mujoco>')
    return mujoco.MjModel.from_xml_string(''.join(parts))
