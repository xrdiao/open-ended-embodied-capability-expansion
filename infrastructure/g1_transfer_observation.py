"""Supervisor-only read-only outcome and process evaluation."""
from collections import Counter, deque
from itertools import product
import numpy as np
import mujoco as mj


class TransferObservation:
    def __init__(self, model, cfg):
        self.m, self.cfg = model, cfg
        self.rules = cfg["rules"]
        self.pelvis = model.body("pelvis").id
        self.payload = model.body(cfg["payload_body"]).id
        self.object_geom = model.geom(cfg["payload_geom"]).id
        self.floor = model.geom(cfg["floor_geom"]).id
        self.tray = model.geom(cfg["tray_base"]).id
        self.source = model.geom(cfg["source_top"]).id
        self.robot = {self.pelvis}
        for i in range(self.pelvis + 1, model.nbody):
            if int(model.body_parentid[i]) in self.robot:
                self.robot.add(i)
        foot_bodies = {model.body(s+"_ankle_roll_link").id for s in ("left","right")}
        hand_bodies = {i for i in self.robot if "_hand_" in model.body(i).name or model.body(i).name.endswith("_wrist_yaw_link")}
        self.feet = {i for i in range(model.ngeom) if model.geom_bodyid[i] in foot_bodies}
        self.hands = {i for i in range(model.ngeom) if model.geom_bodyid[i] in hand_bodies}
        self.forbidden = {model.geom(n).id:n for n in cfg["forbidden_collision_geoms"]}
        self.reviewable_surfaces={model.geom(n).id for n in cfg.get("task_contact_geoms",[])}
        self.contact_details={}
        self.other_collision_samples=self.task_contact_samples=self.robot_payload_samples=0
        assert self.feet and self.hands
        self.corners = np.array(list(product(*[[-x,x] for x in cfg["payload_half_extents_m"]])))
        self.center = np.asarray(cfg["tray_center_xy_m"])
        self.half = np.asarray(cfg["tray_inner_half_extents_xy_m"])
        self.force = np.zeros(6)
        self.vel = np.zeros(6)
        self.objvel = np.zeros(6)
        self.tail = deque(maxlen=round(self.rules["stable_seconds"]/model.opt.timestep))
        self.trace = []
        self.collisions = Counter()
        self.samples = self.collision = self.nonfoot = self.tilt45 = self.drop = 0
        self.hand_samples = self.lift_samples = self.tray_samples = 0
        self.peak_tilt = 0.
        self.initial_xy = None
        self.max_displacement = 0.

    def sample(self, d):
        hit=set()
        nonfoot=hand=source=tray=drop=robot_payload=False
        reviewable=other_collision=False
        seen=set()
        for i in range(d.ncon):
            c=d.contact[i]
            mj.mj_contactForce(self.m,d,i,self.force)
            if c.dist > 0 and self.force[0] <= 1:
                continue
            a,b=map(int,c.geom)
            if self.object_geom in (a,b):
                other=b if a==self.object_geom else a
                source |= other==self.source
                tray |= other==self.tray
                drop |= other==self.floor
                if self.m.geom_bodyid[other] in self.robot:
                    robot_payload=True
                    hand |= other in self.hands
                    if other not in self.hands:
                        hit.add("payload_nonhand_contact")
                        reviewable=True
            for rg,other in ((a,b),(b,a)):
                if self.m.geom_bodyid[rg] not in self.robot:
                    continue
                if other in self.forbidden:
                    hit.add(self.forbidden[other])
                    if other in self.reviewable_surfaces:
                        reviewable=True
                    else:
                        other_collision=True
                if other in self.forbidden or other==self.object_geom or (other==self.floor and rg not in self.feet):
                    key=(self.m.geom(rg).name or f"geom:{rg}",self.m.geom(other).name or f"geom:{other}")
                    row=self.contact_details.setdefault(key,dict(robot_geom=key[0],external_geom=key[1],
                        samples=0,first_sim_s=float(d.time),last_sim_s=float(d.time),
                        peak_normal_force_n=0.,min_distance_m=0.))
                    if key not in seen:row["samples"]+=1;seen.add(key)
                    row["last_sim_s"]=float(d.time)
                    row["peak_normal_force_n"]=max(row["peak_normal_force_n"],float(self.force[0]))
                    row["min_distance_m"]=min(row["min_distance_m"],float(c.dist))
                nonfoot |= other==self.floor and rg not in self.feet
        tilt=float(np.degrees(np.arccos(np.clip(d.xmat[self.pelvis,8],-1,1))))
        self.peak_tilt=max(self.peak_tilt,tilt)
        mj.mj_objectVelocity(self.m,d,mj.mjtObj.mjOBJ_XBODY,self.pelvis,self.vel,0)
        mj.mj_objectVelocity(self.m,d,mj.mjtObj.mjOBJ_XBODY,self.payload,self.objvel,0)
        pos=d.xpos[self.payload].copy()
        corners=pos+self.corners@d.xmat[self.payload].reshape(3,3).T
        bottom=float(corners[:,2].min())
        contained=bool(np.all(np.abs(corners[:,:2]-self.center)<=self.half+self.rules["containment_tolerance_m"]))
        on_tray=tray and abs(bottom-self.cfg["tray_floor_z_m"])<=self.rules["support_tolerance_m"]
        robot_still=(np.linalg.norm(self.vel[3:])<=self.rules["max_linear_speed"] and np.linalg.norm(self.vel[:3])<=self.rules["max_angular_speed"] and tilt<=self.rules["max_tilt_deg"])
        object_still=(np.linalg.norm(self.objvel[3:])<=self.rules["object_max_linear_speed"] and np.linalg.norm(self.objvel[:3])<=self.rules["object_max_angular_speed"])
        effect=bool(contained and on_tray and object_still and not robot_payload)
        self.tail.append((bool(robot_still),effect))
        self.collisions.update(hit);self.collision+=bool(hit);self.nonfoot+=bool(nonfoot);self.tilt45+=tilt>45;self.drop+=bool(drop)
        self.other_collision_samples+=bool(other_collision)
        self.task_contact_samples+=bool(reviewable)
        self.robot_payload_samples+=bool(robot_payload)
        self.hand_samples+=bool(hand);self.lift_samples+=bool(not source and not tray and not drop and bottom>self.cfg["source_top_z_m"]+.025);self.tray_samples+=bool(on_tray)
        if self.initial_xy is None:self.initial_xy=pos[:2].copy()
        self.max_displacement=max(self.max_displacement,float(np.linalg.norm(pos[:2]-self.initial_xy)))
        if self.samples%50==0:
            self.trace.append(dict(t=float(d.time),object_xyz=pos.tolist(),object_bottom_z=bottom,pelvis_xyz=d.xpos[self.pelvis].tolist(),tilt=tilt,hand_contact=bool(hand),robot_payload_contact=bool(robot_payload),source_contact=bool(source),tray_contact=bool(tray),object_on_floor=bool(drop),contained=contained,object_still=bool(object_still),collision_names=sorted(hit)))
        self.samples+=1

    def result(self):
        full=len(self.tail)==self.tail.maxlen
        stable=full and all(v[0] for v in self.tail)
        effect=full and all(v[1] for v in self.tail)
        physical=dict(samples=self.samples,collision_samples=self.collision,collision_geoms=dict(self.collisions),nonfoot_contact_samples=self.nonfoot,tilt_over_45_samples=self.tilt45,object_floor_contact_samples=self.drop,terminal_window_stable=bool(stable),terminal_window_samples=len(self.tail),peak_tilt_deg=self.peak_tilt)
        physical.update(other_collision_samples=self.other_collision_samples,
                        task_contact_samples=self.task_contact_samples,
                        contact_details=list(self.contact_details.values()))
        metrics=dict(task_effect_pass=bool(effect),robot_payload_contact_samples=self.robot_payload_samples,hand_object_contact_samples=self.hand_samples,off_support_lift_samples=self.lift_samples,tray_support_samples=self.tray_samples,max_object_planar_displacement_m=self.max_displacement)
        return physical,metrics
