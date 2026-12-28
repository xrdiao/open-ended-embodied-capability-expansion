"""Training-only kinematic screening and physical execution on shared P08 practice rows."""
import argparse
from collections import Counter
import itertools
import json
from pathlib import Path
import time

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from plant import Plant
from scenes import practice_row

SITE = "panda_tcp"
TABLE_X = .26
PANEL = "paper_panel_6"
SETS = ((40, 40, 28, 22, 22), (36, 38, 22, 22, 24))


def unit(v):
    return v / np.linalg.norm(v)


def orientation(azimuth, pitch, roll):
    a, p = np.deg2rad([azimuth, pitch])
    forward = np.array([np.cos(a)*np.cos(p), np.sin(a)*np.cos(p), np.sin(p)])
    vertical = unit(np.array([0., 0., 1.]) - forward * forward[2])
    return np.column_stack((np.cross(vertical, forward), vertical, forward)) @ Rotation.from_euler(
        "z", roll, degrees=True).as_matrix()


def array(v):
    return np.asarray(v).tolist()


class Planner:
    def __init__(self, sim):
        self.sim = sim
        self.m = sim.model
        self.scratch = mj.MjData(self.m)
        self.site = self.m.site(SITE).id
        self.idx = np.asarray(sim.qadr[:7])
        self.range = self.m.jnt_range[:7] + np.array([.005, -.005])
        self.fingers = [self.m.joint(n).qposadr[0] for n in ("finger_joint1", "finger_joint2")]
        self.table = self.m.geom("table").id
        self.base_geoms = [i for i in range(self.m.ngeom)
                           if self.m.body(self.m.geom_bodyid[i]).name == "link0"
                           and self.m.geom_contype[i]]
        self.wrist_geoms = [i for i in range(self.m.ngeom)
                            if self.m.body(self.m.geom_bodyid[i]).name in ("link5","link6","link7","hand")
                            and self.m.geom_contype[i]]
        self.pad_ids = [i for i in range(self.m.ngeom)
                        if self.m.body(self.m.geom_bodyid[i]).name in ("left_finger", "right_finger")
                        and self.m.geom_contype[i]]
        self.paper_ids = set(self.m.geom(f"paper_panel_{i}").id for i in range(7))
        self.environment = {i for i in range(self.m.ngeom) if self.m.geom_bodyid[i] == 0}
        self.n_ik = 0
        self.screened = Counter()
        self.jpos = np.zeros((3,self.m.nv))
        self.jrot = np.zeros((3,self.m.nv))

    def snapshot(self):
        self.scratch.qpos[:] = self.sim.data.qpos

    def ik(self, xyz, rot, seed, max_error=.002):
        self.n_ik += 1
        start = np.clip(seed, self.range[:,0], self.range[:,1])
        target = self.scratch.site(self.site)
        relative = np.zeros(3)
        def residual(q):
            self.scratch.qpos[self.idx] = q
            mj.mj_kinematics(self.m, self.scratch)
            relative[:] = Rotation.from_matrix(rot.T @ target.xmat.reshape(3,3)).as_rotvec()
            return np.r_[40*(target.xpos-xyz), relative*2., (q-start)*.002]
        def jacobian(q):
            residual(q)
            mj.mj_comPos(self.m,self.scratch)
            mj.mj_jacSite(self.m,self.scratch,self.jpos,self.jrot,self.site)
            x,y,z = relative
            cross = np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
            angle = np.linalg.norm(relative)
            coeff = (1-angle*.5/np.tan(angle*.5))/(angle*angle) if angle>1e-5 else 1/12
            log_jac = np.eye(3)-cross*.5+coeff*(cross@cross)
            return np.vstack((40*self.jpos[:,self.idx],2*log_jac@rot.T@self.jrot[:,self.idx],
                              np.eye(7)*.002))
        sol = least_squares(residual, start, jac=jacobian, bounds=self.range.T, max_nfev=52,
                            ftol=3e-5, gtol=3e-5, xtol=3e-5)
        val = residual(sol.x)
        if np.linalg.norm(val[:3]) / 40. > max_error or np.linalg.norm(val[3:6])/2 > .095:
            return None
        return sol.x

    def clearance(self, q, opening, threshold=-.0002):
        self.scratch.qpos[self.idx] = q
        self.scratch.qpos[self.fingers] = opening
        mj.mj_forward(self.m, self.scratch)
        for c in self.scratch.contact:
            pair = set(c.geom)
            if c.dist < threshold and not pair & self.paper_ids:
                return False
        for base in self.base_geoms:
            for wrist in self.wrist_geoms:
                if mj.mj_geomDistance(self.m, self.scratch, base, wrist, .012, None) < .004:
                    return False
        # Also account for padding surfaces when the global contact margin is zero.
        for pid in self.pad_ids:
            if mj.mj_geomDistance(self.m, self.scratch, self.table, pid, .05, None) < threshold:
                return False
        return True

    def path_clear(self, start, end, opening):
        return all(self.clearance(q, opening) for q in np.linspace(start,end,8))

    def observe(self, tag):
        sim = self.sim
        state = sim.data
        panel_xyz = [array(state.geom(f"paper_panel_{i}").xpos) for i in range(7)]
        record = dict(step=sim.tick, stage=tag, panel_centers=panel_xyz, tcp=array(state.site(SITE).xpos),
                      qpos=array(state.qpos[:9]), receipt_contacts=sim.contacts("receipt"),
                      physical=sim.contact_view["receipt"])
        print(json.dumps(record, ensure_ascii=False), flush=True)
        return np.asarray(panel_xyz)


def candidate_specs(style):
    if style == "curl":
        angles = [(a,p,r) for a,p,r in itertools.product(
            (0,-24,24,-48,48,-72,72), (-45,-30,-15,0), (0,180,-20,20))]
    elif style == "edge":
        angles = [(a,p,r) for a,p,r in itertools.product(
            (0,-25,25,-50,50,-75,75), (0,18,-18,34,-34), (0,180,-20,20,-40,40))]
    return sorted(angles, key=lambda ap: abs(ap[0])*.5+abs(ap[1]+(35 if style=="curl" else 0))*.4
                  + (0 if ap[2] in (0,180) else 6))


def target_points(sim, style):
    p = sim.data.geom(PANEL)
    axes = p.xmat.reshape(3,3)
    e = p.xpos + axes[:,0]*.00654
    if style == "curl":
        for inward in (.002,.0045):
            for side in (0.,-.011,.011):
                yield e-axes[:,0]*inward+axes[:,1]*side
    else:
        for inward in (.015,.012,.009,.006,.003):
            for side in (0.,-.008,.008):
                point = e-axes[:,0]*inward+axes[:,1]*side
                if point[0] < TABLE_X - .004:
                    yield point


def grasp_plan(pl, style, label):
    sim = pl.sim
    start = sim.data.qpos[:7].copy()
    # Different nullspace branches, including mirror elbow offsets. All seeds are only IK guesses.
    seeds = [start, np.array([-.25,.50,0,-2.42,0,2.95,.65]),
             np.array([-.45,1.0,.5,-2.5,-1.3,.65,2.0]),
             np.array([.3,1.2,-.5,-2.7,-2.1,1.0,2.2]),
             np.array([-1.0,.7,.9,-2.2,1.4,1.4,-1.2]),
             np.array([.2,-.7,1.2,-2.2,2.2,2.0,-.7])]
    opening = .005 if style == "curl" else .008
    heights = (.000, .0025) if style == "curl" else (.000, .0035)
    pl.snapshot()
    found = []
    first_feasible = None
    initial_calls = pl.n_ik
    for point in target_points(sim, style):
        for az,pitch,roll in candidate_specs(style):
            if pl.n_ik-initial_calls > 2100:
                return sorted(found,key=lambda row:row["joint_travel"])
            rot = orientation(az,pitch,roll)
            if style == "curl":
                normal = sim.data.geom(PANEL).xmat.reshape(3,3)[:,2]
                if abs(normal @ rot[:,1]) < .70:
                    continue
            for height in heights:
                pos = point+np.array([0.,0.,height]) - rot[:,2]*.0015
                pre_xyz = pos-rot[:,2]*.034
                above_xyz = pre_xyz + np.array([0.,0.,.095])
                lift_xyz = pos + np.array([0.,0.,.057])
                for seed in seeds:
                    grip=pl.ik(pos,rot,seed,max_error=.0013)
                    if grip is None:
                        pl.screened["grasp_ik"] += 1
                        continue
                    if not pl.clearance(grip,opening):
                        pl.screened["grasp_clearance"] += 1
                        continue
                    pre=pl.ik(pre_xyz,rot,grip)
                    if pre is None or not pl.path_clear(pre,grip,opening):
                        pl.screened["entry"] += 1
                        continue
                    above=pl.ik(above_xyz,rot,pre)
                    if above is None or not pl.path_clear(above,pre,opening) or not pl.path_clear(start,above,opening):
                        above=pre
                    lift=pl.ik(lift_xyz,rot,grip)
                    if lift is None or not pl.path_clear(grip,lift,.0005):
                        pl.screened["lift"] += 1
                        continue
                    if not pl.path_clear(start,above,opening):
                        pl.screened["approach"] += 1
                        continue
                    rel = np.linalg.norm(above-start)
                    spec=dict(style=style,label=label,angles=[az,pitch,roll],opening=opening,
                              target=array(pos), entry=array(pre_xyz), lift_target=array(lift_xyz),
                              above=array(above), pre=array(pre), grip=array(grip), lift=array(lift),
                              planned_from=array(start),joint_travel=float(rel),
                              ik_calls=pl.n_ik,tcp_rot=array(rot))
                    found.append(spec)
                    first_feasible = pl.n_ik if first_feasible is None else first_feasible
                    break
                if len(found)>=5:
                    return sorted(found,key=lambda row:row["joint_travel"])
                if first_feasible is not None and pl.n_ik-first_feasible>200:
                    return sorted(found,key=lambda row:row["joint_travel"])
    return sorted(found,key=lambda row:row["joint_travel"])


def transition(sim, joints=None, jaw=None, steps=20):
    old = sim.data.ctrl.copy()
    new = old.copy()
    if joints is not None:
        new[:7] = joints
    if jaw is not None:
        new[7] = np.clip(jaw/.04*255., 0, 255)
    for t in np.linspace(1/steps,1,steps):
        sim.step(old+(new-old)*(3*t*t-2*t*t*t))
        if sim.finished:
            break


def go(pl, position, rotation, steps=24):
    start = pl.sim.data.ctrl[:7].copy()
    pl.snapshot()
    q = pl.ik(position,rotation,start,max_error=.003)
    if q is None:
        raise RuntimeError(f"unreachable transfer waypoint xyz={array(position)}")
    transition(pl.sim,q,steps=steps)


def close_and_lift(pl, plan):
    sim = pl.sim
    transition(sim, plan["above"],plan["opening"],steps=60)
    transition(sim, plan["pre"],steps=42)
    transition(sim, steps=14)
    pl.observe("pregrasp")
    transition(sim,plan["grip"],steps=40)
    transition(sim, steps=20)
    tcp = sim.data.site(SITE)
    dist = np.linalg.norm(tcp.xpos - plan["target"])
    if dist > .002:
        # Correct small persistent gravity/servo offsets using measured kinematics.
        correction = np.asarray(plan["target"])-tcp.xpos
        if dist < .015:
            pl.snapshot()
            q=pl.ik(np.asarray(plan["target"])+correction,np.asarray(plan["tcp_rot"]),sim.data.ctrl[:7])
            if q is not None and pl.path_clear(sim.data.qpos[:7].copy(),q,plan["opening"]):
                transition(sim,q,steps=22)
                transition(sim,steps=20)
    pl.observe("reached")
    transition(sim,jaw=0,steps=30)
    pl.observe("closed")
    start=sim.data.site(SITE).xpos.copy()
    az,pitch,roll=plan["angles"]
    offset_dir=np.array([np.cos(np.deg2rad(az)),np.sin(np.deg2rad(az)),0.])
    # Match the bending ticket during peel. Once clear, roll the pitch back so
    # gravity bears on the jaw rather than pulling the ticket out of the mouth.
    carry_pitch = min(pitch,-38)
    lift_path = ((.012,.002),(.028,.008),(.049,.013),(.074,.017),(.103,.021))
    for i,(dz,advance) in enumerate(lift_path):
        tilt=pitch+min((i+1)/4.,1.)*(carry_pitch-pitch)
        rot=orientation(az,tilt,roll)
        point=start+advance*offset_dir+np.array([0.,0.,dz])
        go(pl,point,rot,steps=20)
        pl.observe(f"lift_arc_{i}")
        if not sim.contact_view["receipt"]["robot_contact"]:
            return False
    lifted=pl.observe("cleared_bench")
    plan["carry_rot"]=rot.tolist()
    plan["carry_pitch"]=carry_pitch
    return float(lifted[:,2].min()) > .025 and sim.contact_view["receipt"]["robot_contact"]


def deliver(pl, plan):
    sim = pl.sim
    tx,ty,bottom,_,_ = sim.meta["targets"][0]["tray"]
    tcp=sim.data.site(SITE)
    rot=np.asarray(plan.get("carry_rot",plan["tcp_rot"]))
    def center():
        return np.mean([sim.data.geom(f"paper_panel_{i}").xpos for i in range(7)],axis=0)
    offset=center()-tcp.xpos
    high=np.array([tx,ty,.145])-offset
    lift=tcp.xpos.copy()
    az,_,roll=plan["angles"]
    pitch=plan.get("carry_pitch",plan["angles"][1])
    for i,pos in enumerate(np.linspace(lift,high,13)[1:]):
        ratio=min((i+1)/4.,1.)
        rot=orientation(az,pitch+ratio*(7.-pitch),roll)
        # Preserve immediate clearance while unpitching; raise the wrist gradually.
        pos[2]=lift[2]+(i+1)/12*(max(high[2],lift[2])-lift[2])
        go(pl,pos,rot,19)
        pl.observe(f"transfer_{i}")
        if not sim.contact_view["receipt"]["robot_contact"]:
            raise RuntimeError("grip lost during transfer")
    pl.observe("over_tray")
    for _ in range(4):
        points=np.array([sim.data.geom(f"paper_panel_{i}").xpos for i in range(7)])
        actual=tcp.xpos.copy()
        shift=np.r_[np.clip([tx,ty]-center()[:2],-.022,.022),
                    -np.clip(points[:,2].min()-(bottom+.028),0,.023)]
        if np.linalg.norm(shift)>0.002:
            go(pl,actual+shift,rot,23)
        if not sim.contact_view["receipt"]["robot_contact"]:
            raise RuntimeError("grip lost before release")
    pl.observe("before_release")
    transition(sim,jaw=.035,steps=28)
    go(pl,high,rot,32)
    transition(sim,steps=64)
    pl.observe("stable_check")


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("seed",type=int)
    parser.add_argument("out",type=Path)
    parser.add_argument("--style",choices=["curl","edge"],default="curl")
    parser.add_argument("--candidate",type=int,default=0)
    parser.add_argument("--screen-only",action="store_true")
    args=parser.parse_args()
    if args.seed < 1500:
        parser.error("Use the independent training seed range 1500 and up.")
    t0=time.monotonic(); cpu=time.process_time()
    row = practice_row("P08",args.seed)
    sim=Plant(row,args.out,capture=True)
    pl=Planner(sim)
    reason="no_feasible_grasp"
    try:
        pl.observe("initial")
        plans=grasp_plan(pl,args.style,"initial")
        (args.out/"plans.json").write_text(json.dumps(dict(ik_calls=pl.n_ik,rejected=dict(pl.screened),plans=plans),indent=2)+"\n")
        print(json.dumps({"found_plans":len(plans),"ik_calls":pl.n_ik}),flush=True)
        if args.screen_only:
            reason="screen_only"
        elif plans and close_and_lift(pl,plans[args.candidate]):
            deliver(pl,plans[args.candidate])
            reason="independent_training_demonstration"
        elif plans:
            reason="paper_not_fully_lifted"
    except (RuntimeError,ValueError,IndexError) as exc:
        reason="exploration_interrupted"
        (args.out/"exception.txt").write_text(str(exc)+"\n")
        print(str(exc),flush=True)
    finally:
        sim.finish(reason)
        result=json.loads((args.out/"result.json").read_text())
        if sim.renderer:
            for camera in ("overhead","overview","wrist"):
                (args.out/f"final-{camera}.png").write_bytes(sim.capture(camera))
        sim.close()
        (args.out/"cost.json").write_text(json.dumps(dict(host=__import__("socket").gethostname(),
            wall_s=time.monotonic()-t0,process_cpu_s=time.process_time()-cpu,control_steps=sim.tick,
            ik_calls=pl.n_ik,seed=args.seed,candidate=args.candidate,style=args.style,result=result),
            indent=2,ensure_ascii=False)+"\n")


if __name__=="__main__":
    main()
