"""Fit a three-finger grasp to an upright cylinder using public collision geometry."""
import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

def search(model_path, start_qpos, actuators, radius_m, height_m, side='right',
           max_results=12):
    """Return collision-checked local-frame grasp candidates for an upright cylinder.

    start_qpos is an observed pose in the public MJCF qpos layout. Actuator metadata
    is a list of dictionaries with name, joint, and command_range. The cylinder
    dimensions come from observations. The result does not include an arm motion.
    """
    if side not in ('left','right') or not .010 <= radius_m <= .08 or not .04 <= height_m <= .20:
        raise ValueError('Unsupported side or cylinder dimensions')
    radius, height = float(radius_m), float(height_m)
    names = [a['name'] for a in actuators]
    ranges = np.array([a['command_range'] for a in actuators])
    spec=mj.MjSpec.from_file(str(model_path))
    block=spec.worldbody.add_body(name='cylinder_proxy',mocap=True)
    block.add_geom(name='estimated_sample',type=mj.mjtGeom.mjGEOM_CYLINDER,
                   size=[radius,height*.5,0],contype=0,conaffinity=0)
    m=spec.compile()
    d=mj.MjData(m)
    addresses=np.array([m.joint(a.get('joint',a['name'])).qposadr[0] for a in actuators])
    start=np.asarray(start_qpos,dtype=float)
    if start.shape!=(m.nq,) or not np.isfinite(start).all():
        raise ValueError('Expected finite model qpos')
    proxy=m.geom('estimated_sample').id
    wrist=m.body(f'{side}_wrist_yaw_link').id
    digits=['thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1']
    ids=[names.index(f'{side}_hand_{n}_joint') for n in digits]
    low,high=ranges[ids].T
    s=1 if side=='right' else -1
    groups={}
    for p in ('palm','thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1'):
        body=m.body(f'{side}_hand_{p}_link').id if p!='palm' else wrist
        groups[p]=[i for i in range(m.ngeom) if m.geom_contype[i] and m.geom_bodyid[i]==body]
    d.qpos[:]=start
    mj.mj_kinematics(m,d)
    wp,wr=d.xpos[wrist].copy(), d.xmat[wrist].reshape(3,3).copy()
    local_collision=np.array([i for v in groups.values() for i in v])
    mesh_vertices={}
    for i in local_collision:
        typ=m.geom_type[i]
        if typ==mj.mjtGeom.mjGEOM_MESH:
            mesh=m.geom_dataid[i]
            start_v=m.mesh_vertadr[mesh]
            mesh_vertices[i]=m.mesh_vert[start_v:start_v+m.mesh_vertnum[mesh]].copy()
        else:
            mesh_vertices[i]=np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)])*m.geom_size[i]

    def update(center, finger, roll):
        d.qpos[addresses[ids]]=finger
        d.mocap_pos[0]=wp+wr@center
        r=Rotation.from_matrix(wr@Rotation.from_rotvec([-roll,0,0]).as_matrix())
        d.mocap_quat[0]=np.roll(r.as_quat(),1)
        mj.mj_kinematics(m,d)

    def distance(part, segment=None):
        if segment is not None:
            return mj.mj_geomDistance(m,d,groups[part][-1],proxy,.3,segment)
        return min(mj.mj_geomDistance(m,d,g,proxy,.3,None) for g in groups[part])

    def table_gap(center,roll):
        vertical=np.array([0,np.sin(roll),np.cos(roll)])
        result=1.
        for i in local_collision:
            points=mesh_vertices[i]@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]
            low=((points-wp)@wr-center)@vertical
            result=min(result,low.min()+height*.5)
        return result

    candidates=[]
    for roll in (0.,s*.24,-s*.24,s*.42,-s*.42):
        for thumb in ('thumb_2','thumb_1'):
            for finger in ('index_1','index_0'):
                contacts=[thumb,finger,finger.replace('index','middle')]
                other=[p for p in groups if p not in contacts]
                def fingervec(x):
                    return np.array([x[3],x[4],x[5],x[6],x[7],x[6],x[7]])

                def cost(x):
                    center=x[:3]
                    update(center,fingervec(x),roll)
                    ds=np.array([distance(p) for p in contacts])
                    ds2=np.array([distance(p) for p in other])
                    return np.r_[(ds-.0002)*120,
                                 np.minimum(ds2+.001,0)*130,
                                 min(table_gap(center,roll)-.007,0)*130,
                                 (center[0]-.138)*1.2, (center[1]-s*.027)*1.3,
                                 center[2]*1.2, x[3]*.026, (x[7]-s*.55)*.019]
                origin=np.array([.135,s*.032,0,0,-s*.50,-s*.42,s*.48,s*.44])
                bounds_lo=np.r_[[.088,-.060,-.027],low[:5]]
                bounds_hi=np.r_[[.178,.080,.027],high[:5]]
                x=least_squares(cost,np.clip(origin,bounds_lo+1e-5,bounds_hi-1e-5),
                                bounds=(bounds_lo,bounds_hi),diff_step=5e-4,max_nfev=75).x
                center=x[:3]
                close=fingervec(x)
                update(center,close,roll)
                distances=[distance(p) for p in contacts]
                normals=[]
                for p in contacts:
                    seg=np.zeros(6)
                    distance(p,seg)
                    at=wr.T@(seg[3:]-wp)-center
                    hor=Rotation.from_rotvec([roll,0,0]).apply(at)[:2]
                    normals.append(hor/max(np.linalg.norm(hor),1e-6))
                opposition=min(np.dot(normals[0], n) for n in normals[1:])
                clearance=table_gap(center,roll)
                for opened_thumb in (0,-s*.15,s*.35,-s*.30):
                    opened=np.array([0,opened_thumb,0,0,0,0,0])
                    opened=np.clip(opened,low,high)
                    vertical=np.array([0,np.sin(roll),np.cos(roll)])
                    gap=1.
                    table=1.
                    for dz in np.linspace(0,.105,8):
                        cp=center-dz*vertical
                        update(cp,opened,roll)
                        gap=min(gap,min(distance(p) for p in groups))
                        table=min(table,table_gap(cp,roll))
                    if gap<.0015 or table<.005:
                        continue
                    crossing=0.
                    for a in (.2,.4,.6,.8):
                        update(center,opened+a*(close-opened),roll)
                        crossing=min(crossing,min(distance(p) for p in groups))
                    score=float(sum(abs(np.array(distances)))+max(0,opposition+.45)*.017+
                                max(0,-crossing-.001)*2.5+max(0,.006-clearance)*3+
                                max(0,.007-gap)*.42+abs(roll)*.003)
                    tight=np.clip(close+np.array([0,-s*.12,-s*.12,s*.15,s*.15,s*.15,s*.15]),low,high)
                    candidates.append(dict(side=side,roll=roll,center=center,ids=ids,opened=opened,
                                           close=close,tight=tight,contacts=contacts,distances=distances,
                                           opposition=opposition,entry_gap=gap,table_gap=clearance,
                                           crossing=crossing,score=score,height=height))
    return sorted(candidates,key=lambda c:c['score'])[:max_results]
