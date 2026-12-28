"""Private scripted reference for practice and independent demonstrations."""
from __future__ import annotations
import argparse
from pathlib import Path
import json

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from plant import Plant
from scenes import practice_row


class Controller:
    def __init__(self, sim):
        self.sim = sim
        self.model = sim.model
        self.ik_data = mj.MjData(sim.model)
        self.ctrl = sim.data.ctrl.copy()

    def pose(self, site, start, xyz, rot):
        arm = slice(start,start+6+(self.sim.task!="A05"))
        target = self.ctrl[arm].copy()
        ids = np.asarray(self.sim.qadr[arm])
        bound = self.model.actuator_ctrlrange[arm]
        self.ik_data.qpos[:] = self.sim.data.qpos
        clip = np.clip(target,bound[:,0]+.0001,bound[:,1]-.0001)
        def residual(q):
            self.ik_data.qpos[ids] = q
            mj.mj_kinematics(self.model,self.ik_data)
            tcp = self.ik_data.site(site)
            dr = Rotation.from_matrix(np.asarray(tcp.xmat).reshape(3,3).T @ rot).as_rotvec()
            return np.r_[(np.asarray(tcp.xpos)-xyz)*30,dr*2.0,(q-clip)*.015]
        result = least_squares(residual,clip,bounds=(bound[:,0]+.0001,bound[:,1]-.0001),
                               max_nfev=110,ftol=.00001)
        error = residual(result.x)
        rotation_tol = .52 if self.sim.task=="P08" else .30
        if np.linalg.norm(error[:3])>.20 or np.linalg.norm(error[3:6])>rotation_tol:
            raise RuntimeError(f"IK {site} xyz={xyz}: position error m {error[:3]/30}; rot {error[3:6]/2}")
        action = self.ctrl.copy()
        action[arm] = result.x
        return action

    def transition(self, goal, duration):
        previous = self.ctrl.copy()
        for i in range(1,duration+1):
            t = i/duration
            action = previous+(3*t*t-2*t*t*t)*(goal-previous)
            limits = self.model.actuator_ctrlrange
            self.sim.step(np.clip(action,limits[:,0],limits[:,1]))
        self.ctrl = goal.copy()

    def waypoint(self, site, arm, xyz, rot, duration):
        self.transition(self.pose(site,arm,np.asarray(xyz),rot),duration)

    def straight(self, site, arm, xyz, rot, count=4, duration=14):
        start = self.sim.data.site(site).xpos.copy()
        path = np.linspace(start,np.asarray(xyz),count+1)[1:]
        for point in path:
            self.waypoint(site,arm,point,rot,duration)

    def placed_pose(self, site, body, rot, center):
        tcp = self.sim.data.site(site)
        obj = self.sim.data.body(body)
        held = tcp.xmat.reshape(3,3).T @ (obj.xpos-tcp.xpos)
        return np.asarray(center)-rot@held

    def grip(self, actuator, value, duration):
        goal = self.ctrl.copy()
        goal[actuator] = value
        self.transition(goal,duration)

    def hold(self, steps):
        self.transition(self.ctrl,steps)

    def note(self, txt, body=None):
        details = self.sim.contacts(body) if body else []
        xyz = self.sim.data.body(body).xpos.tolist() if body else None
        print(json.dumps({"step":self.sim.tick,"phase":txt,"xyz":xyz,"contacts":details}),flush=True)


def x02(c, row, approach=.024):
    site = "link_tcp"
    c.grip(7,0.,16)
    for target in c.sim.meta["targets"]:
        name = target["id"]
        q = c.sim.data.body(name)
        x,y,z = q.xpos.copy()
        yaw = Rotation.from_matrix(q.xmat.reshape(3,3)).as_euler("xyz")[2]
        rot = Rotation.from_euler("z",yaw).as_matrix() @ np.diag([-1,1,-1])
        tx,ty,bottom,_,_ = target["tray"]
        c.waypoint(site,0,(x,y,.17),rot,36)
        c.waypoint(site,0,(x,y,approach),rot,30)
        c.grip(7,240.,22)
        c.note("closed",name)
        c.waypoint(site,0,(x,y,.17),rot,30)
        c.note("lifted",name)
        if c.sim.data.body(name).xpos[2]<.065:
            raise RuntimeError(f"{name} didn't lift")
        hold = float(c.sim.data.joint("left_driver_joint").qpos[0])*300+24
        c.grip(7,min(hold,240.),18)
        c.straight(site,0,(tx,ty,.175),rot,count=10,duration=18)
        c.note("above_slot",name)
        if c.sim.data.body(name).xpos[2]<.07:
            raise RuntimeError(f"{name} was lost during transfer")
        release = c.placed_pose(site,name,rot,(tx,ty,bottom+.080))
        c.straight(site,0,release,rot,count=4,duration=16)
        c.note("before_release",name)
        c.grip(7,0.,22)
        c.waypoint(site,0,(tx,ty,.17),rot,25)
        c.note("released",name)
    c.hold(25)
    c.sim.finish("independent_expert", c.sim.meta["missing"])


def a05(c,row):
    left,right = "left/gripper","right/gripper"
    x,y,z = c.sim.data.body("sample").xpos.copy()
    tx,ty,bottom,_,_ = c.sim.meta["targets"][0]["tray"]
    # ALOHA sites point local X along the finger pair; local Z is the wrist's up axis.
    fl = np.array([[0,0,1],[0,1,0],[-1,0,0]])
    fr = np.diag([-1.,-1.,1.]) @ fl
    c.grip(6,.036,15); c.grip(13,.036,15)
    c.waypoint(left,0,(x-.026,y,.145),fl,45)
    c.waypoint(left,0,(x-.026,y,.045),fl,38)
    c.grip(6,.004,35)
    c.note("left_closes","sample")
    c.waypoint(left,0,(x-.026,y,.145),fl,36)
    c.note("left_lifts","sample")
    if c.sim.data.body("sample").xpos[2]<.065:
        raise RuntimeError("left didn't lift")
    ml = np.eye(3)
    mr = np.diag([-1.,-1.,1.])
    hy = .18
    hz = .19
    c.waypoint(left,0,(-.11,hy,hz),ml,55)
    c.waypoint(left,0,(-.034,hy,hz),ml,26)
    c.note("left_in_shared_space","sample")
    o = c.sim.data.body("sample").xpos.copy()
    c.waypoint(right,7,(.17,o[1],o[2]),mr,45)
    c.waypoint(right,7,(o[0]+.030,o[1],o[2]),mr,32)
    c.grip(13,.004,32)
    c.note("right_closes","sample")
    c.grip(6,.037,26)
    c.waypoint(left,0,(-.20,hy,hz),ml,35)
    c.waypoint(right,7,(.28,hy,hz),mr,35)
    c.note("right_carries","sample")
    if c.sim.data.body("sample").xpos[0]<.13:
        raise RuntimeError("right didn't carry away")
    approach = c.placed_pose(right,"sample",fr,(tx,ty,.18))
    from scipy.spatial.transform import Slerp
    tcp = c.sim.data.site(right)
    current_rot = np.asarray(tcp.xmat).reshape(3,3).copy()
    state = c.sim.data.body("sample").xpos.copy()
    rotations = Slerp([0,1],Rotation.from_matrix(np.stack([current_rot,fr])))
    place_target = np.array([tx,ty,bottom+.082])
    for t in np.linspace(.08,1,13):
        tcp = c.sim.data.site(right)
        obj = c.sim.data.body("sample")
        held = tcp.xmat.reshape(3,3).T @ (obj.xpos-tcp.xpos)
        rotation = rotations(t).as_matrix()
        cent = state+t*(place_target-state)
        c.waypoint(right,7,cent-rotation@held,rotation,18)
        if not any(x[1].startswith("right/") for x in c.sim.contacts("sample")):
            break
    if c.sim.data.body("sample").xpos[2]<.065:
        c.grip(13,.037,26)
        obj = c.sim.data.body("sample").xpos.copy()
        c.waypoint(right,7,(obj[0],obj[1],.15),fr,36)
        c.straight(right,7,(obj[0],obj[1],obj[2]+.006),fr,count=4,duration=15)
        c.grip(13,.002,35)
        c.waypoint(right,7,(obj[0],obj[1],.15),fr,38)
    for _ in range(2):
        tcp = c.sim.data.site(right).xpos.copy()
        obs = c.sim.data.body("sample").xpos.copy()
        desired = tcp + np.array([tx,ty,bottom+.095]) - obs
        c.waypoint(right,7,desired,fr,28)
    c.note("right_before_release","sample")
    c.grip(13,.037,28)
    c.waypoint(right,7,approach,fr,28)
    c.note("right_released","sample")
    c.hold(25)
    c.sim.finish("independent_expert")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("task", choices=["X02","A05"])
    parser.add_argument("seed",type=int)
    parser.add_argument("output",type=Path)
    parser.add_argument("--approach",type=float,default=.024)
    args = parser.parse_args()
    row = practice_row(args.task,args.seed)
    simulator = Plant(row,args.output,capture=False)
    control = Controller(simulator)
    try:
        if args.task=="X02":
            x02(control,row,args.approach)
        else:
            a05(control,row)
    except RuntimeError:
        simulator.finish("development_script_interrupted")
        raise
    finally:
        simulator.close()


if __name__=="__main__":
    main()
