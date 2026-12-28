import json
import math
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation

ROOT = Path.cwd()
for skill in ('g1-dex3-cylinder-preshape', 'observed-support-arm-path'):
    sys.path.insert(0, str(ROOT/'skills'/skill))
sys.path.insert(0,str(ROOT/'work/deps'))
from dex3 import CylinderPreshape
from grasp_wrench import lifting_capacity
from staged_preshape import transit_with_staged_preshape

MODEL = ROOT/'robot/scene.xml'
ACT = json.loads((ROOT/'interface.json').read_text())['actuators']


class Arm:
    def __init__(self, side, sample=None):
        if sample is None:
            self.m = mj.MjModel.from_xml_path(str(MODEL))
            self.sample_geom = None
        else:
            center,radius,height = sample
            spec = mj.MjSpec.from_file(str(MODEL))
            proxy = spec.worldbody.add_body(name='observed_sample_proxy',mocap=True)
            proxy.add_geom(name='observed_sample_shape',type=mj.mjtGeom.mjGEOM_CYLINDER,
                           size=[radius+.004,height*.5+.004,0],contype=0,conaffinity=0)
            self.m = spec.compile()
            self.sample_geom = self.m.geom('observed_sample_shape').id
        self.sample_check = False
        self.d = mj.MjData(self.m)
        if sample is not None:
            self.d.mocap_pos[0] = center
        self.stand = self.m.key('stand').qpos.copy()
        self.qa = np.array([int(self.m.joint(a['joint']).qposadr[0]) for a in ACT])
        self.limits = np.array([a['command_range'] for a in ACT])
        self.ids = np.array([i for i,a in enumerate(ACT) if a['name'].startswith(
            tuple(side+'_'+n for n in ('shoulder','elbow','wrist')))])
        self.dofs = np.array([int(self.m.joint(ACT[i]['joint']).dofadr[0]) for i in self.ids])
        self.fingers = np.array([i for i,a in enumerate(ACT) if a['name'].startswith(side+'_hand_')])
        self.wrist = self.m.body(side+'_wrist_yaw_link').id
        self.arm_bodies = {i for i in range(self.m.nbody) if self.m.body(i).name.startswith(
            tuple(side+'_'+n for n in ('shoulder','elbow','wrist','hand')))}
        self.hand_bodies = {i for i in self.arm_bodies if
                            self.m.body(i).name.startswith(side+'_hand_') or i == self.wrist}
        collision = np.flatnonzero(self.m.geom_contype)
        body = self.m.geom_bodyid
        self.active = np.array([i for i in collision if body[i] in self.arm_bodies])
        self.vertices = {}
        for i in self.active:
            if self.m.geom_type[i] != mj.mjtGeom.mjGEOM_MESH:
                continue
            index = self.m.geom_dataid[i]
            start = self.m.mesh_vertadr[index]
            mesh = self.m.mesh_vert[start:start+self.m.mesh_vertnum[index]].copy()
            hull = ConvexHull(mesh)
            edges = np.unique(np.sort(np.vstack((hull.simplices[:,[0,1]],
                                                 hull.simplices[:,[0,2]],
                                                 hull.simplices[:,[1,2]])),axis=1),axis=0)
            vertex_ids = np.asarray(hull.vertices)
            local_index = np.full(len(mesh),-1)
            local_index[vertex_ids] = np.arange(len(vertex_ids))
            self.vertices[i] = mesh[vertex_ids],local_index[edges]
        excluded = {int(x) for x in self.m.exclude_signature}
        self.pairs = []
        for i in self.active:
            for j in collision:
                a,b = int(body[i]),int(body[j])
                if a == b or self.m.body_parentid[a] == b or self.m.body_parentid[b] == a:
                    continue
                if a in self.hand_bodies and b in self.hand_bodies:
                    continue
                if j in self.active and j < i:
                    continue
                if (min(a,b)<<16)+max(a,b) in excluded:
                    continue
                self.pairs.append((i,j))
        self.pairs = np.array(self.pairs,dtype=int)
        self.support_hull = None
        self.rrt_count = 0
        self.transit_margin = 0.
        self.failures = dict(ik=0,self=0,surface=0,sample=0)

    def fk(self,q,root=None,rotation=None):
        self.d.qpos[:] = self.stand
        self.d.qpos[:3] = 0 if root is None else root
        self.d.qpos[3:7] = (1,0,0,0) if rotation is None else Rotation.from_matrix(rotation).as_quat(scalar_first=True)
        self.d.qpos[self.qa] = q
        mj.mj_kinematics(self.m,self.d)

    def wrist_pose(self,q,root,rotation):
        self.fk(q,root,rotation)
        return self.d.xpos[self.wrist].copy(), self.d.xmat[self.wrist].reshape(3,3).copy()

    def self_clear(self,q):
        self.fk(q)
        i,j = self.pairs.T
        broad = np.linalg.norm(self.d.geom_xpos[i]-self.d.geom_xpos[j],axis=1)
        cutoff = self.m.geom_rbound[i]+self.m.geom_rbound[j]+.004
        for a,b in self.pairs[broad<cutoff]:
            distance = mj.mj_geomDistance(self.m,self.d,int(a),int(b),.07,None)
            if distance < -.0015:
                return False
        return True

    def contact_band(self, q, root, rotation, side, regions, height):
        self.fk(q, root, rotation)
        center = self.d.geom_xpos[self.sample_geom]
        contacts = []
        for region in regions:
            body = self.m.body(f'{side}_hand_{region}_link').id
            geoms = self.active[self.m.geom_bodyid[self.active] == body]
            samples = []
            for geom in geoms:
                witness = np.zeros(6)
                distance = mj.mj_geomDistance(self.m, self.d, int(geom), self.sample_geom, .05, witness)
                samples.append((distance, witness[3:].copy() - center))
            if not samples:
                return None
            distance, point = min(samples, key=lambda pair: pair[0])
            if not -.011 <= distance <= .007 or abs(point[2]) > height * .5 - .004:
                return None
            contacts.append(point)
        thumb, index, middle = [point[2] for point in contacts]
        if abs(index - middle) < .009:
            if abs(thumb - (index + middle)*.5) >= .015:
                return None
            index_share = .5
        else:
            geometric = (thumb - middle) / (index - middle)
            if not -.08 <= geometric <= 1.08:
                return None
            index_share = float(np.clip(geometric, .32, .68))

        shares = (index_share, 1. - index_share)
        thumb_axis = np.r_[contacts[0][:2], 0.]
        if any(np.linalg.norm(point[:2]) < .007 for point in contacts):
            return shares, [0., 0., 0.], np.zeros(3)
        thumb_axis /= np.linalg.norm(thumb_axis)
        radius = float(self.m.geom_size[self.sample_geom,0] - .004)
        capacity = [lifting_capacity(contacts, radius, mu)[0] for mu in (.35, .55, .75)]
        return shares, capacity, thumb_axis

    def support_clear(self,q,root,rotation,points,plane):
        self.fk(q,root,rotation)
        if self.sample_check and self.sample_geom is not None:
            center = self.d.geom_xpos[self.sample_geom]
            distance = np.linalg.norm(self.d.geom_xpos[self.active]-center,axis=1)
            near = distance < (self.m.geom_rbound[self.active]+self.m.geom_rbound[self.sample_geom]+.007)
            for index in self.active[near]:
                gap = mj.mj_geomDistance(self.m,self.d,int(index),self.sample_geom,.04,None)
                if gap < .003:
                    self.failures['sample'] += 1
                    return False
        if self.support_hull is None:
            try:
                self.support_hull = ConvexHull(np.asarray(points,dtype=float)[:,:2]).equations
            except QhullError:
                return False
        normals = self.support_hull[:,:2]
        offsets = self.support_hull[:,2]
        for i,(vertices,edges) in self.vertices.items():
            z = self.d.geom_xpos[i,2]
            if z-self.m.geom_rbound[i] > plane+.012+self.transit_margin:
                continue
            body = self.m.geom_bodyid[i]
            cutoff = plane+self.transit_margin+(-.010 if body in self.hand_bodies else .009)
            R = self.d.geom_xmat[i].reshape(3,3)
            world = vertices@R.T+self.d.geom_xpos[i]
            low = world[:,2]<cutoff
            if not low.any():
                continue
            at_floor = world[low,:2]
            crossing = edges[low[edges[:,0]]!=low[edges[:,1]]]
            if len(crossing):
                p1,p2 = world[crossing[:,0]],world[crossing[:,1]]
                t = (cutoff-p1[:,2])/(p2[:,2]-p1[:,2])
                at_floor = np.concatenate((at_floor,p1[:,:2]+t[:,None]*(p2[:,:2]-p1[:,:2])))
            # A table edge can certify separation. Ambiguous projections are rejected.
            if not np.any(np.min(at_floor@normals.T+offsets,axis=0)>.024):
                return False
        return True

    def segment(self,a,b,root,rotation,plane,points):
        steps = max(3, int(np.ceil(np.max(np.abs(b-a))/.046))+1)
        for q in np.linspace(a,b,steps):
            if not self.self_clear(q):
                self.failures['self'] += 1
                return False
            if not self.support_clear(q,root,rotation,points,plane):
                self.failures['surface'] += 1
                return False
        return True

    def compensate(self, nominal, measured, nominal_root, nominal_R, root, rotation, offset=None):
        target,wanted = self.wrist_pose(nominal,nominal_root,nominal_R)
        if offset is not None:
            target = target + offset
        corrected = measured.copy()
        corrected[self.ids] = nominal[self.ids]
        jacp,jacr = np.zeros((3,self.m.nv)),np.zeros((3,self.m.nv))
        for _ in range(5):
            position,actual = self.wrist_pose(corrected,root,rotation)
            orientation_error = Rotation.from_matrix(wanted@actual.T).as_rotvec()
            error = np.r_[target-position,.25*orientation_error]
            if np.linalg.norm(error)<.002:
                break
            mj.mj_comPos(self.m,self.d)
            mj.mj_jacBody(self.m,self.d,jacp,jacr,self.wrist)
            J = np.vstack((jacp[:,self.dofs],.25*jacr[:,self.dofs]))
            delta = J.T@np.linalg.solve(J@J.T+.0017*np.eye(6),error)
            corrected[self.ids] = np.clip(corrected[self.ids]+np.clip(delta,-.043,.043),
                                           *self.limits[self.ids].T)
        position,actual = self.wrist_pose(corrected,root,rotation)
        position_error = float(np.linalg.norm(target-position))
        angle_error = float(Rotation.from_matrix(wanted@actual.T).magnitude())
        return corrected[self.ids],position_error,angle_error

    def solve(self, baseline, seed, root, base_R, point, orientation):
        lo,hi = self.limits[self.ids].T
        jacp,jacr = np.zeros((3,self.m.nv)),np.zeros((3,self.m.nv))
        def set_configuration(x):
            q = baseline.copy()
            q[self.ids] = x
            self.fk(q,root,base_R)
            wrist_R = self.d.xmat[self.wrist].reshape(3,3)
            return Rotation.from_matrix(orientation.T@wrist_R).as_rotvec()

        def error(x):
            rv = set_configuration(x)
            return np.r_[(self.d.xpos[self.wrist]-point)*8,rv*.58,
                         (x-seed[self.ids])*.006]

        def jac(x):
            rv = set_configuration(x)
            mj.mj_comPos(self.m,self.d)
            mj.mj_jacBody(self.m,self.d,jacp,jacr,self.wrist)
            a,b,c = rv
            skew = np.array([[0.,-c,b],[c,0.,-a],[-b,a,0.]])
            angle = np.linalg.norm(rv)
            coeff = 1/12 if angle<.0001 else (1-.5*angle/np.tan(.5*angle))/angle**2
            correction = np.eye(3)-.5*skew+coeff*(skew@skew)
            return np.vstack((8*jacp[:,self.dofs],.58*correction@orientation.T@jacr[:,self.dofs],
                              .006*np.eye(len(self.ids))))

        result = least_squares(error,np.clip(seed[self.ids],lo+1e-6,hi-1e-6),jac=jac,
                               bounds=(lo,hi),max_nfev=40,ftol=.003)
        if np.linalg.norm(result.fun[:3]) > .009*8 or np.linalg.norm(result.fun[3:6]) > .105*.58:
            return None
        q = baseline.copy()
        q[self.ids] = result.x
        return q

    def curve(self, start, root, base_R, points, wrist_R, plane, surface):
        path = []
        q = start.copy()
        for point in points:
            nxt = self.solve(q,q,root,base_R,point,wrist_R)
            if nxt is None:
                self.failures['ik'] += 1
                return None
            if not self.segment(q,nxt,root,base_R,plane,surface):
                return None
            path.append(nxt)
            q = nxt
        return path


def staged_transit(arm, start, entry, fingers, opened, root, rotation, plane, surface, side):
    pregrasp = entry.copy()
    pregrasp[fingers] = opened
    if not arm.segment(entry,pregrasp,root,rotation,plane,surface):
        return None
    clear = lambda a,b: arm.segment(a,b,root,rotation,plane,surface)
    if clear(start,entry):
        return [start,entry,pregrasp]
    ids = arm.ids
    sign = 1 if side=='left' else -1
    start_seeds = []
    for bend in (.38,-.38,.72,-.68):
        for move in (0.,-.21,.25):
            q = start.copy()
            q[ids[3]] = float(np.clip(q[ids[3]]+bend,*arm.limits[ids[3]]))
            q[ids[0]] = float(np.clip(q[ids[0]]+move,*arm.limits[ids[0]]))
            if clear(start,q):
                if clear(q,entry):
                    return [start,q,entry,pregrasp]
                start_seeds.append(q)
    for a in start_seeds:
        for mix in (.35,.65,1.):
            for outward in (0.,.27):
                b = a.copy()
                b[ids[0]] = (1-mix)*a[ids[0]]+mix*entry[ids[0]]
                b[ids[1]] = float(np.clip(entry[ids[1]]+sign*outward,*arm.limits[ids[1]]))
                if clear(a,b) and clear(b,entry):
                    return [start,a,b,entry,pregrasp]
    if arm.rrt_count>=2:
        return None
    arm.rrt_count += 1
    return transit_with_staged_preshape(arm,start,entry,fingers,opened,root,rotation,plane,surface)



def rank_candidates(hand, q, center, height, raised_grip, candidates):
    """Check Dex3 contact geometry without running IK for each discrete seed."""
    ranked = []
    for candidate in candidates:
        contact_pose = q.copy()
        contact_pose[candidate['ids']] = candidate['close']
        wrist, actual = hand.wrist_pose(contact_pose, np.zeros(3), np.eye(3))
        wanted = Rotation.from_euler('x', candidate['roll']).as_matrix()
        rotation = wanted @ actual.T
        position = center + [0., 0., raised_grip] - wanted @ candidate['center']
        root = position - rotation @ wrist
        band = hand.contact_band(contact_pose, root, rotation, candidate['side'],
                                 candidate['contacts'], height)
        if band is not None:
            _, capacity, _ = band
            ranked.append((capacity[0] + .65 * capacity[1] + .25 * capacity[2],
                           candidate['score'], candidate))
    ranked.sort(key=lambda row: (-row[0], row[1]))
    used = {id(row[2]) for row in ranked}
    return [row[2] for row in ranked] + [candidate for candidate in candidates if id(candidate) not in used]


def pickup(q,root,R,center,radius,height,plane,surface):
    skill = CylinderPreshape(MODEL, ACT)
    named = dict(zip(skill.names,q))
    local_sample = R.T@(center-root)
    primary = 'left' if local_sample[1]>0 else 'right'
    arms = (primary,'right' if primary=='left' else 'left')
    heading = math.atan2(R[1,0],R[0,0])
    raised_grip = float(np.clip(height*.13, .009, .016))
    for side in arms:
        hand = Arm(side,(center,radius,height))
        candidates = skill.candidates(named,radius_m=radius,height_m=height,side=side,max_results=32)
        print('candidates',side,len(candidates),flush=True)
        candidates = rank_candidates(hand, q, center, height, raised_grip, candidates)
        print('wrench-ordered candidate count', side, len(candidates), flush=True)
        reached = 0
        descent_ok = band_ok = lift_ok = transit_ok = 0
        for spec in candidates:
            for twist in (0.,-.32,.32,-.65,.65,-.94,.94):
                wrist_R = Rotation.from_euler('zx',[heading+twist,0.]).as_matrix() @ Rotation.from_euler('x',spec['roll']).as_matrix()
                raise_xyz = np.array([0., 0., raised_grip])
                target = center + raise_xyz - wrist_R @ spec['center']
                top = target+[0,0,.098]
                seeds = [q.copy() for _ in range(4)]
                for j,span in enumerate((.30,.65),1):
                    seeds[j][hand.ids[1]] = span if side=='left' else -span
                    seeds[j][hand.ids[3]] = 1.0 if j==1 else .35
                seeds[3][hand.ids] = [-.99,.29 if side=='left' else -.29,0.,.36,0.,-.10,0.]
                for seed in seeds[:3]:
                    entry = hand.solve(q,seed,root,R,top,wrist_R)
                    if entry is None:
                        continue
                    reached += 1
                    pre = entry.copy()
                    pre[spec['ids']] = spec['opened']
                    descent = hand.curve(pre,root,R,np.linspace(top,target,10)[1:],wrist_R,plane,surface)
                    if descent is None:
                        continue
                    descent_ok += 1
                    at = descent[-1]
                    contact_pose = at.copy()
                    contact_pose[spec['ids']] = spec['close']
                    force_share = hand.contact_band(contact_pose, root, R, side, spec['contacts'], height)
                    if force_share is None:
                        continue
                    band_ok += 1
                    force_share, capacity, thumb_axis = force_share
                    firm = at.copy()
                    firm[spec['ids']] = spec['tight']
                    lift = hand.curve(firm,root,R,np.linspace(target,target+[0,0,.100],7)[1:],
                                      wrist_R,plane,surface)
                    if lift is None:
                        continue
                    lift_ok += 1
                    hand.transit_margin = .036
                    hand.sample_check = True
                    try:
                        path = staged_transit(hand,q,entry,spec['ids'],spec['opened'],
                                              root,R,plane,surface,side)
                    finally:
                        hand.transit_margin = 0.
                        hand.sample_check = False
                    if path is None:
                        continue
                    transit_ok += 1
                    spec = dict(spec, center=spec['center'] - wrist_R.T @ raise_xyz)
                    return dict(side=side, path=path, descent=descent, lift=lift, spec=spec,
                                grasp_raise=raised_grip, force_share=force_share, wrench_capacity=capacity, thumb_axis=thumb_axis,
                                wrist_R=wrist_R, center=center, root=root, base_R=R,
                                surface=np.asarray(surface), plane=float(plane))
        print('arm search',side,dict(reachable=reached,descent=descent_ok,band=band_ok,lift=lift_ok,transit=transit_ok),hand.failures,flush=True)
    return None


def main():
    import pickle
    packet = Path(sys.argv[1])
    with packet.open('rb') as f:
        request = pickle.load(f)
    value = pickup(**request)
    with Path(sys.argv[2]).open('wb') as f:
        pickle.dump(value,f)
    print('pickup_plan', value is not None, flush=True)


if __name__ == '__main__':
    main()
