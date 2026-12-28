"""Approach surveyed stairs, climb to a marker, stand, and read a visible gauge."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

from gauge import read_dial
from policy_adapter import Policy, LOW, HIGH, wrap, yaw_of, yaw_matrix
from public_quadruped import EVIDENCE, Robot, JOINTS
from terrain import Terrain


def encode(x):
    if isinstance(x,np.ndarray):
        return x.tolist()
    if isinstance(x,np.generic):
        return x.item()
    raise TypeError(type(x).__name__)


class Mission:
    def __init__(self, robot, label, terrain, model, speed, reverse=False, damping=0., overview_camera="scene_overview", gauge_camera="scene_gauge_view", stop_short=0.):
        self.robot = robot
        self.label = label
        self.terrain = terrain
        self.policy = Policy(model,terrain)
        self.speed = float(speed)
        self.reverse = reverse
        self.damping = damping
        self.overview_camera = overview_camera
        self.gauge_camera = gauge_camera
        self.stop_short = stop_short
        self.events = (EVIDENCE/f"{label}_events.jsonl").open("x",buffering=1)
        robot.command_log = (EVIDENCE/f"{label}_commands.jsonl").open("x",buffering=1)

    def event(self,name,**data):
        row=dict(event=name,**data)
        line=json.dumps(row,default=encode)
        self.events.write(line+"\n")
        print(line,flush=True)

    def run(self, check_stand=False, prior_trace=None):
        bot, land = self.robot, self.terrain
        bot.ready()
        self.event("public_terrain", goal=land.goal, marker_radius=land.marker_radius,treads=land.treads)
        st=bot.state()
        initial=st["q"]
        target_previous=initial.copy()
        final_yaw=wrap(land.yaw + (np.pi if self.reverse else 0.))
        bot.service("enable")
        st=bot.state()
        start=st["stamp"]
        turning=True
        stable_at=None
        stable_range=[]
        crossed=np.zeros(len(land.treads),dtype=bool)
        if prior_trace:
            for line in prior_trace.read_text().splitlines():
                r=json.loads(line)
                if r["event"]=="tread_crossing" and 0 < r["index"] <= len(crossed):
                    crossed[r["index"]-1]=True
            if not np.all(crossed) or land.height(st["pos"][None,:2])[0] < land.treads[-1]["z"]:
                raise ValueError("Resume requires an observed climb trace and current landing odometry")
            self.event("resume_from_observed_landing",trace=prior_trace.name,pose=st["pos"])
        goal_tolerance=min(.10,land.marker_radius*.72)
        if not 0. <= self.stop_short < goal_tolerance:
            raise ValueError("Viewing clearance must keep the chosen pose inside the marker")
        motion_goal=land.goal[:2]-self.stop_short*land.axis
        self.event("viewing_stop_target", xy=motion_goal, marker=land.goal[:2])
        fine_stop=bool(prior_trace and np.linalg.norm(st["pos"][:2]-land.goal[:2])<goal_tolerance)
        k=0
        while True:
            k+=1
            elapsed=(st["stamp"]-start)*1e-9
            pos=st["pos"]; yaw=yaw_of(st["rot"])
            if st["rot"][2,2] < .62 or pos[2] < .29:
                raise RuntimeError(f"Unstable base at {pos.round(3)}, up={st['rot'][2,2]:.3f}")
            heading_error=wrap(final_yaw-yaw)
            linear_speed=np.linalg.norm(st["v"])
            angular_speed=np.linalg.norm(st["omega"])
            delta=land.goal[:2]-pos[:2]
            distance=np.linalg.norm(delta)
            steer=motion_goal-pos[:2]
            steer_dist=np.linalg.norm(steer)
            along,_=land.coordinates(pos[:2])
            if abs(heading_error)<.23:
                turning=False
            if check_stand or elapsed<1.30:
                command=np.zeros(3)
            elif turning:
                command=np.array([0.,0.,np.clip(1.6*heading_error,-.72,.72)])
            else:
                vmax=self.speed
                if steer_dist < min(.057,goal_tolerance*.72):
                    fine_stop=True
                if distance > goal_tolerance or steer_dist > goal_tolerance:
                    fine_stop=False
                if fine_stop:
                    xy=np.zeros(2)
                elif steer_dist < .30:
                    # Overcome the policy's low-velocity stance deadband, then stop with hysteresis.
                    xy=steer/max(steer_dist,1e-6) * min(vmax,max(.18,1.18*steer_dist))
                else:
                    xy=steer*min(1.18,vmax/steer_dist)
                yaw_command=0. if fine_stop else np.clip(1.45*heading_error,-.55,.55)
                command=np.r_[yaw_matrix(st["rot"]).T@xy,yaw_command]
                for i,tread in enumerate(land.treads):
                    if not crossed[i] and along>=tread["start"]:
                        crossed[i]=True
                        self.event("tread_crossing", index=i+1,terrain_height_m=tread["z"],pose=pos,sim_stamp=st["stamp"])
                if (distance<goal_tolerance and np.all(crossed) and linear_speed<.14 and
                        angular_speed<.25 and st["rot"][2,2]>.94):
                    if stable_at is None:
                        stable_at=st["stamp"]
                        stable_range=[]
                    stable_range.append([st["stamp"],distance,linear_speed,angular_speed,pos[2]])
                    if st["stamp"]-stable_at>=1_850_000_000:
                        self.event("stable_marker_hold", samples=len(stable_range),
                                   duration_s=(st["stamp"]-stable_at)/1e9,
                                   max_center_error_m=max(v[1] for v in stable_range),
                                   max_linear_mps=max(v[2] for v in stable_range),
                                   max_angular_radps=max(v[3] for v in stable_range),
                                   pose=pos,sim_stamp=st["stamp"])
                        break
                else:
                    stable_at=None
            target=self.policy.target(st,command)
            blend=np.clip(elapsed/1.05,0.,1.)
            desired=(1.-blend)*initial+blend*target
            if self.damping:
                desired-=self.damping*st["dq"]
                desired=target_previous+np.clip(desired-target_previous,-.15,.15)
            target_previous=np.clip(desired,LOW,HIGH)
            bot.send(JOINTS,target_previous)
            if k%15==1:
                self.event("tracking",elapsed_s=elapsed,pos=pos,v=st["v"],omega=st["omega"],
                           up=st["rot"][2,2],yaw=yaw,command=command,q=st["q"])
            if check_stand and elapsed>=4:
                self.event("standing_probe_complete",pose=pos)
                return
            if elapsed>38:
                raise RuntimeError(f"Tracking time budget exhausted at {pos.round(3)}")
            st=bot.state(st["stamp"])
        before=bot.state()
        overview=bot.snapshot(f"{self.label}_arrived",self.overview_camera)
        image1=bot.snapshot(f"{self.label}_read1",self.gauge_camera)
        bot.update(.38)
        image2=bot.snapshot(f"{self.label}_read2",self.gauge_camera)
        after=bot.state()
        distance_after=np.linalg.norm(after["pos"][:2]-land.goal[:2])
        if distance_after>land.marker_radius or after["rot"][2,2]<.92:
            raise RuntimeError(f"Inspection pose unstable during camera acquisition: {distance_after:.3f} m")
        readings=[read_dial(f) for f in (image1,image2)]
        if image1["stamp"]>=image2["stamp"] or abs(readings[0]["pointer_clockwise_from_top_deg"]-readings[1]["pointer_clockwise_from_top_deg"])>2:
            raise RuntimeError("Dial readings differ by more than 2 degrees")
        self.event("public_inspection_complete",position=after["pos"],marker_error_m=distance_after,
                   inspection_camera=self.gauge_camera,gauge=readings,
                   survey_stamp=overview["stamp"],gauge_stamps=[image1["stamp"],image2["stamp"]],
                   inspection_pose_stamps=[before["stamp"],after["stamp"]])


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("label")
    cli.add_argument("--model",type=Path,required=True)
    cli.add_argument("--terrain",type=Path,required=True)
    cli.add_argument("--speed",type=float,default=.40)
    cli.add_argument("--check-stand",action="store_true")
    cli.add_argument("--reverse",action="store_true")
    cli.add_argument("--servo-damping",type=float,default=0.)
    cli.add_argument("--resume-trace",type=Path)
    cli.add_argument("--overview-camera",default="scene_overview")
    cli.add_argument("--gauge-camera",default="scene_gauge_view")
    cli.add_argument("--stop-short",type=float,default=0.)
    args=cli.parse_args()
    terrain=Terrain(np.load(args.terrain))
    robot=Robot()
    mission=None
    try:
        mission=Mission(robot,args.label,terrain,args.model,args.speed,args.reverse,args.servo_damping,
                        args.overview_camera,args.gauge_camera,args.stop_short)
        mission.run(args.check_stand,args.resume_trace)
    except Exception as exc:
        if mission:
            mission.event("failed",reason=str(exc))
        raise
    finally:
        try:
            robot.close()
        finally:
            if mission:
                mission.events.close()
            if robot.command_log:
                robot.command_log.close()


if __name__=="__main__":
    main()
