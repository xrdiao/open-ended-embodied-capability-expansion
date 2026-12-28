"""Supervisor-only physics diagnostics. Never affects control or public DDS."""
from collections import Counter,deque
import mujoco
import numpy as np
from pathlib import Path


def contact_category(phase, mode, other, ground):
    # The SDK's commanded lowering/down/rising posture may use nonfoot support.
    # Contacts elsewhere or during locomotion cannot be excused by that posture.
    if other not in ground:
        return 'unexpected'
    if mode=='sport':
        if phase in ('rise','lower','down'):
            return 'posture_ground_support'
        if phase in ('stand','move'):
            return 'unexpected'
    return 'unclassified'


class Observer:
    def __init__(self,m,meta):
        self.m=m;self.base=m.body('base').id
        self.robot={self.base}
        for i in range(self.base+1,m.nbody):
            if int(m.body_parentid[i]) in self.robot:self.robot.add(i)
        self.forbidden={m.geom(n).id:n for n in meta.get('forbidden_collision_geoms',[])}
        self.feet={m.geom(n).id for n in ('FL','FR','RL','RR')}
        self.ground=set(meta.get('ground_geoms',['floor']))
        self.rules=meta.get('rules',{})
        self.force=np.zeros(6);self.velocity=np.zeros(6)
        self.collisions=Counter();self.collision_samples=0;self.nonfoot_contacts=0;self.tilt_over_45_samples=0
        self.nonfoot_by_category=Counter();self.nonfoot_details={}
        self.tail=deque(maxlen=max(1,round(self.rules.get('stable_seconds',1.0)/m.opt.timestep)))
        self.samples=0
        self.joints=[i for i in range(m.njnt) if int(m.jnt_type[i]) in
                     (int(mujoco.mjtJoint.mjJNT_HINGE),int(mujoco.mjtJoint.mjJNT_SLIDE))]
        self.joint_names=[m.joint(i).name or f"joint_{i}" for i in self.joints]
        self.joint_qposadr=np.asarray([m.jnt_qposadr[i] for i in self.joints],dtype=np.int32)
        self.joint_dofadr=np.asarray([m.jnt_dofadr[i] for i in self.joints],dtype=np.int32)
        self.actuator_names=[m.actuator(i).name or f"actuator_{i}" for i in range(m.nu)]
        self.joint_position_history=[];self.joint_velocity_history=[]
        self.joint_generalized_torque_history=[];self.actuator_force_history=[]
        self.contact_sample_index=[];self.contact_geom_a=[];self.contact_geom_b=[]
        self.contact_distance=[];self.contact_wrench=[];self.contact_frame=[]
        self.contact_time=[]
    def sample(self,d,tilt,phase=None,mode=None):
        # Supervisor-only full-rate telemetry. This does not alter DDS, commands,
        # task-visible observations, controller timing, or evaluation thresholds.
        if not hasattr(self,"_sample_times"): self._sample_times=[]
        self._sample_times.append(float(d.time))
        self.joint_position_history.append(np.asarray(d.qpos[self.joint_qposadr],dtype=np.float64).copy())
        self.joint_velocity_history.append(np.asarray(d.qvel[self.joint_dofadr],dtype=np.float64).copy())
        self.joint_generalized_torque_history.append(np.asarray(d.qfrc_actuator[self.joint_dofadr],dtype=np.float64).copy())
        self.actuator_force_history.append(np.asarray(d.actuator_force,dtype=np.float64).copy())
        hit=set();categories=set();seen=set()
        for i in range(d.ncon):
            c=d.contact[i];a,b=map(int,c.geom)
            mujoco.mj_contactForce(self.m,d,i,self.force)
            self.contact_sample_index.append(self.samples)
            self.contact_geom_a.append(a);self.contact_geom_b.append(b)
            self.contact_distance.append(float(c.dist))
            self.contact_wrench.append(self.force.copy())
            self.contact_frame.append(np.asarray(c.frame,dtype=np.float64).copy())
            self.contact_time.append(float(d.time))
            if float(c.dist)>0 and float(self.force[0])<=1:continue
            for other,r in ((a,b),(b,a)):
                if int(self.m.geom_bodyid[r]) not in self.robot:continue
                if other in self.forbidden:hit.add(self.forbidden[other])
                if r not in self.feet and int(self.m.geom_bodyid[other]) not in self.robot:
                    rname=self.m.geom(r).name or f'geom:{r}'
                    oname=self.m.geom(other).name or f'geom:{other}'
                    category=contact_category(phase,mode,oname,self.ground)
                    categories.add(category)
                    key=(str(mode),str(phase),rname,oname,category)
                    row=self.nonfoot_details.setdefault(key,dict(mode=mode,phase=phase,robot_geom=rname,
                        external_geom=oname,category=category,samples=0,first_sim_s=float(d.time),
                        last_sim_s=float(d.time),peak_normal_force_n=0.,min_distance_m=0.))
                    if key not in seen:row['samples']+=1;seen.add(key)
                    row['last_sim_s']=float(d.time)
                    row['peak_normal_force_n']=max(row['peak_normal_force_n'],float(self.force[0]))
                    row['min_distance_m']=min(row['min_distance_m'],float(c.dist))
        self.collisions.update(hit);self.collision_samples+=bool(hit)
        if categories:
            self.nonfoot_contacts+=1
            # A physical sample is counted once. Unexpected outranks uncertain
            # and both outrank intended support; pair-level records stay intact.
            category='unexpected' if 'unexpected' in categories else ('unclassified' if 'unclassified' in categories else 'posture_ground_support')
            self.nonfoot_by_category[category]+=1
        self.tilt_over_45_samples+=tilt>45
        mujoco.mj_objectVelocity(self.m,d,mujoco.mjtObj.mjOBJ_XBODY,self.base,self.velocity,0)
        speed=float(np.linalg.norm(self.velocity[3:]));angular=float(np.linalg.norm(self.velocity[:3]))
        self.tail.append((speed,angular,tilt));self.samples+=1
    def save_telemetry(self,path):
        """Persist complete sampled joint/actuator/contact histories outside Agent IO."""
        path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
        np.savez_compressed(path,
            time_s=np.asarray([float(t) for t in getattr(self,'_sample_times',[])],dtype=np.float64),
            joint_names=np.asarray(self.joint_names,dtype='U'),
            joint_position=np.asarray(self.joint_position_history,dtype=np.float64),
            joint_velocity=np.asarray(self.joint_velocity_history,dtype=np.float64),
            joint_generalized_torque=np.asarray(self.joint_generalized_torque_history,dtype=np.float64),
            actuator_names=np.asarray(self.actuator_names,dtype='U'),
            actuator_force=np.asarray(self.actuator_force_history,dtype=np.float64),
            contact_sample_index=np.asarray(self.contact_sample_index,dtype=np.int64),
            contact_time_s=np.asarray(self.contact_time,dtype=np.float64),
            contact_geom_a=np.asarray(self.contact_geom_a,dtype=np.int32),
            contact_geom_b=np.asarray(self.contact_geom_b,dtype=np.int32),
            contact_distance_m=np.asarray(self.contact_distance,dtype=np.float64),
            contact_wrench_local=np.asarray(self.contact_wrench,dtype=np.float64).reshape(-1,6),
            contact_frame=np.asarray(self.contact_frame,dtype=np.float64).reshape(-1,9))
        return dict(path=str(path),samples=self.samples,joint_count=len(self.joints),
            actuator_count=self.m.nu,contact_rows=len(self.contact_sample_index))

    def result(self):
        complete=len(self.tail)==self.tail.maxlen
        tail=np.asarray(self.tail) if self.tail else np.zeros((0,3))
        stable=bool(complete and np.all(tail[:,0]<=self.rules.get('max_linear_speed',.08)) and
            np.all(tail[:,1]<=self.rules.get('max_angular_speed',.15)) and np.all(tail[:,2]<=self.rules.get('max_tilt_deg',15)))
        return dict(samples=self.samples,collision_samples=self.collision_samples,collision_geoms=dict(self.collisions),
            nonfoot_contact_samples=self.nonfoot_contacts,tilt_over_45_samples=self.tilt_over_45_samples,
            nonfoot_samples_by_category=dict(self.nonfoot_by_category),nonfoot_contact_details=list(self.nonfoot_details.values()),
            terminal_window_stable=stable,terminal_window_samples=len(self.tail),
            terminal_speed_max=float(tail[:,0].max()) if len(tail) else None,
            terminal_angular_speed_max=float(tail[:,1].max()) if len(tail) else None,
            terminal_tilt_max=float(tail[:,2].max()) if len(tail) else None)
