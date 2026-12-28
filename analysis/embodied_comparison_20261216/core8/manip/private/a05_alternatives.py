"""Exercise one independent ALOHA 2 practice route per arm and retain physical evidence."""
from __future__ import annotations

import argparse
from pathlib import Path
import json

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares

from expert import Controller
from plant import Plant, write_json
from scenes import practice_row

SEED = 943


class Experiment(Controller):
    def __init__(self, plant, side):
        super().__init__(plant)
        self.active = slice(0,7) if side=="left" else slice(7,14)
        self.parked = slice(7,14) if side=="left" else slice(0,7)
        self.anchor = self.ctrl.copy()
        self.phase = "initial"
        self.records = []
        self.log = (plant.output/"sample-motion.jsonl").open("x",buffering=1)
        joint = plant.model.joint("sample")
        self.dof = int(joint.dofadr[0])
        self.observe()

    def observe(self):
        obj = self.sim.data.body("sample")
        speed = self.sim.data.qvel[self.dof:self.dof+3].tolist()
        contacts = self.sim.contacts("sample")
        row = {"step":self.sim.tick,"phase":self.phase,"xyz":obj.xpos.tolist(),
               "linear_velocity_m_s":speed,"contact_forces_N":contacts}
        self.records.append(row)
        self.log.write(json.dumps(row,separators=(",",":"))+"\n")

    def control_step(self, action):
        if not np.array_equal(action[self.parked],self.anchor[self.parked]):
            raise RuntimeError("parked arm command changed")
        low,high = self.model.actuator_ctrlrange.T
        self.sim.step(np.clip(action,low,high))
        self.observe()

    def transition(self, goal, duration):
        previous=self.ctrl.copy()
        for j in range(1,duration+1):
            t=j/duration
            self.control_step(previous+(3*t*t-2*t*t*t)*(goal-previous))
        self.ctrl=goal.copy()

    def closest_right_tcp(self, target):
        q_indices=np.asarray(self.sim.qadr[7:13])
        limits=self.model.actuator_ctrlrange[7:13]
        starting=self.ctrl[7:13].copy()
        self.ik_data.qpos[:]=self.sim.data.qpos
        # Regularization holds a close solution toward the neutral joint configuration.
        def residual(q):
            self.ik_data.qpos[q_indices]=q
            mj.mj_kinematics(self.model,self.ik_data)
            measured = self.ik_data.site("right/gripper").xpos
            return np.r_[15*(measured-target),.006*(q-starting)]
        rng = np.random.default_rng(SEED)
        candidates = [starting] + [rng.uniform(limits[:,0],limits[:,1]) for _ in range(16)]
        solutions = [least_squares(residual,q,bounds=(limits[:,0],limits[:,1]),max_nfev=90)
                     for q in candidates]
        solution=min(solutions,key=lambda result:np.linalg.norm(result.fun[:3]))
        residual(solution.x)
        planned=self.ik_data.site("right/gripper").xpos.tolist()
        control=self.ctrl.copy()
        control[7:13]=solution.x
        return control,planned


def right_only(exp):
    target=exp.sim.data.body("sample").xpos.copy()
    exp.phase="right_open"
    exp.grip(13,.036,20)
    control, planned=exp.closest_right_tcp(target)
    exp.phase="right_approach"
    exp.transition(control,90)
    exp.hold(22)
    actual=exp.sim.data.site("right/gripper").xpos.copy()
    exp.phase="right_close_at_closest_approach"
    exp.grip(13,.002,45)
    exp.hold(34)
    return {"requested_sample_xyz":target.tolist(),"optimized_tcp_xyz":planned,
            "actual_tcp_xyz_before_closure":actual.tolist(),
            "actual_tcp_distance_from_original_sample_m":float(np.linalg.norm(actual-target))}


def left_only(exp):
    sim=exp.sim
    x,y,_ = sim.data.body("sample").xpos.copy()
    site = "left/gripper"
    gripper_down = np.array([[0,0,1],[0,1,0],[-1,0,0]],dtype=float)
    forward = np.eye(3)
    exp.phase="left_pick"
    exp.grip(6,.036,25)
    exp.waypoint(site,0,(x-.026,y,.145),gripper_down,45)
    exp.waypoint(site,0,(x-.026,y,.045),gripper_down,38)
    exp.grip(6,.004,35)
    exp.waypoint(site,0,(x-.026,y,.145),gripper_down,36)
    if sim.data.body("sample").xpos[2]<.065:
        raise RuntimeError("left arm did not pick up the sample")
    exp.phase="left_carry_to_shared"
    exp.waypoint(site,0,(-.11,.18,.21),forward,55)
    exp.waypoint(site,0,(-.075,.18,.23),forward,22)
    options=((.253,.18,.230),(.205,.18,.230),(.160,.18,.230))
    for target in options:
        try:
            goal=exp.pose(site,0,np.asarray(target),forward)
            break
        except RuntimeError:
            continue
    else:
        raise RuntimeError("none of the predeclared inertial endpoints is reachable")
    base=exp.ctrl.copy()
    exp.phase="left_inertial_release"
    for k in range(1,17):
        action=base+(goal-base)*(k/16)
        if k>=11:
            action[6]=.037
        exp.control_step(action)
    goal[6]=.037
    exp.ctrl=goal
    exp.phase="left_after_release"
    exp.hold(58)
    return {"inertial_target_tcp_xyz":list(target),"swing_control_steps":16,
            "gripper_open_requested_at_swing_step":11,
            "tray_world_xy":sim.meta["targets"][0]["tray"][:2]}


def classify(exp, extra, side, error):
    part = exp.records
    airborne = [r for r in part if r["xyz"][2]>.07 and not r["contact_forces_N"]]
    shared_support = [r for r in part if abs(r["xyz"][0])<.355 and r["xyz"][2]>-.65
                      and any(body=="world" for _,body,_ in r["contact_forces_N"])]
    active_contact = [r for r in part if any(b.startswith(f"{side}/") for _,b,_ in r["contact_forces_N"])]
    offside = "left" if side=="right" else "right"
    parked_contact = any(any(b.startswith(f"{offside}/") for _,b,_ in row["contact_forces_N"])
                         for row in part)
    count = 0
    with (exp.sim.output/"trajectory.jsonl").open() as trace:
        for line in trace:
            row = json.loads(line)
            assert np.array_equal(np.asarray(row["ctrl"])[exp.parked],exp.anchor[exp.parked])
            count += 1
    max_point=max(part,key=lambda r:r["xyz"][0])
    first_release=next((r for r in airborne if r["phase"]=="left_inertial_release"),None)
    write_json(exp.sim.output/"alternative.json",{
        "seed":SEED,"active_arm":side,"raw_route":extra,"error":error,
        "last_step":exp.sim.tick,"trace_ticks":count,"parked_actuator_targets_constant":True,
        "parked_arm_contact_observed":parked_contact,"active_arm_first_contact":active_contact[0] if active_contact else None,
        "shared_stationary_surface_contact_steps":[r["step"] for r in shared_support],
        "release_first_airborne":first_release,"furthest_positive_x":max_point,"final_sample":part[-1],
        "scope":"One measured route on the unchanged practice scene. Other trajectories remain outside these observations.",
    })


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("arm",choices=["left","right"])
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    sim=Plant(practice_row("A05",SEED),args.out,capture=False)
    test=Experiment(sim,args.arm)
    error=None
    extra={}
    try:
        extra=(left_only if args.arm=="left" else right_only)(test)
    except (ValueError,RuntimeError) as exc:
        error=str(exc)
    finally:
        sim.finish("single_arm_practice")
        test.log.close()
        classify(test,extra,args.arm,error)
        sim.close()
