"""Panda workstation bridge: robot-only public feedback, optional private object and lid observation."""
import json
import numpy as np
import mujoco as mj
import panda_workcell as common

OriginalArm=common.arm_server.Arm
OriginalObservation=common.TidyObservation

class RobotOnlyArm(OriginalArm):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        bodies={self.m.body('link0').id}
        for i in range(1,self.m.nbody):
            if int(self.m.body_parentid[i]) in bodies:bodies.add(i)
        self.joints=[j for j in self.joints if int(self.m.jnt_bodyid[j]) in bodies]
        assert len(self.joints)==9,'unexpected public Panda joint count'

class LiddedObservation(OriginalObservation):
    def __init__(self,m,d,record,meta=None):
        self.lid=(meta or {}).get('lid')
        if self.lid:
            j=m.joint(self.lid['joint']).id
            self.lid_qadr=int(m.jnt_qposadr[j]);self.lid_vadr=int(m.jnt_dofadr[j])
        super().__init__(m,d,record,meta)
    def snapshot(self,support=None):
        value=super().snapshot(support)
        if self.lid:
            value['lid']={'angle_rad':float(self.d.qpos[self.lid_qadr]),'velocity_rad_s':float(self.d.qvel[self.lid_vadr])}
        return value
    def close(self):
        super().close()
        if not self.lid:return
        p=self.record/'evaluation.json';result=json.loads(p.read_text())
        m,d=self.m,self.d;meta=self.lid;box=self.trays[0]
        samples=[r for r in self.trace if r['sim_s']>=float(d.time)-meta['stable_window_s']]+[result['final']]
        span=samples[-1]['sim_s']-samples[0]['sim_s']
        lid_contact=0;lidbody=m.body(meta['body']).id
        for ct in d.contact[:d.ncon]:
            a,b=map(int,ct.geom);ab,bb=int(m.geom_bodyid[a]),int(m.geom_bodyid[b])
            if (ab in self.arm and bb==lidbody) or (bb in self.arm and ab==lidbody):lid_contact+=1
        lo=np.array(box['center'])-box['inner_half_size'];hi=np.array(box['center'])+box['inner_half_size']
        yaw=float(box.get('yaw_rad',0.))
        c,s=np.cos(yaw),np.sin(yaw)
        W=np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])
        origin=np.array([*box['center'],0.])
        inside={}
        for name,body in self.ids.items():
            low=[];high=[]
            for g in range(m.ngeom):
                if int(m.geom_bodyid[g])!=body or not (m.geom_contype[g] or m.geom_conaffinity[g]):continue
                R=W@d.geom_xmat[g].reshape(3,3);s=m.geom_size[g];t=int(m.geom_type[g]);pos=origin+W@(d.geom_xpos[g]-origin)
                if t==int(mj.mjtGeom.mjGEOM_BOX):e=np.abs(R)@s
                elif t==int(mj.mjtGeom.mjGEOM_CYLINDER):e=s[0]*np.sqrt(np.maximum(0,1-R[:,2]**2))+s[1]*np.abs(R[:,2])
                else:raise ValueError('unhandled item geometry '+name)
                low.append(pos-e);high.append(pos+e)
            lower=np.min(low,axis=0);upper=np.max(high,axis=0)
            inside[name]={'bounds_min_m':lower.tolist(),'bounds_max_m':upper.tolist(),
                'horizontal_margin_m':float(min(np.min(lower[:2]-lo),np.min(hi-upper[:2]))),
                'height_above_rim_m':float(upper[2]-box['wall_top_z']),
                'within_closed_volume_2mm_tolerance':bool(np.all(lower[:2]>=lo-.002) and np.all(upper[:2]<=hi+.002) and lower[2]>=box['bottom_top_z']-.002 and upper[2]<=box['wall_top_z']+.002)}
        max_angle=max(abs(row['lid']['angle_rad']-meta['closed_angle_rad']) for row in samples)
        max_speed=max(abs(row['lid']['velocity_rad_s']) for row in samples)
        result['lid_evaluation']={'final_angle_rad':float(d.qpos[self.lid_qadr]),'final_velocity_rad_s':float(d.qvel[self.lid_vadr]),'stable_span_s':span,'max_abs_angle_rad_in_window':max_angle,'max_abs_velocity_rad_s_in_window':max_speed,'arm_lid_contacts_final':lid_contact,
            'closed_stable_after_release':bool(span>=meta['stable_window_s']-.15 and max_angle<=meta['closed_tolerance_rad'] and max_speed<=meta['stable_velocity_rad_s'] and lid_contact==0),
            'bounds_frame':{'origin_xy_m':box['center'],'yaw_rad':yaw,'convention':'box-aligned axes rotated about container center, z unchanged'},'contained_objects':inside,'all_objects_within_closed_volume':all(x['within_closed_volume_2mm_tolerance'] for x in inside.values())}
        from experiment_evaluation import storage_review
        if self.meta.get('lid') and self.trays:
            result['semantic_evaluation_v2']=storage_review(self.m,self.meta,result,self.trace)
        p.write_text(json.dumps(result,indent=2)+'\n')

common.arm_server.Arm=RobotOnlyArm
common.TidyObservation=LiddedObservation
if __name__=='__main__':common.main()
